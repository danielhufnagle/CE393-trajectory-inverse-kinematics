-- Helper functions injected into the scene as a customization script by asti_sim.py.
-- Running them inside CoppeliaSim keeps each control step to a single remote call.
sim=require'sim'
simIK=require'simIK'

function sysCall_init()
    asti=sim.getObject('/Asti')
    legs={}
    for _,side in ipairs({'left','right'}) do
        local tip=sim.getObject('/Asti/'..side..'FootTip')
        local target=sim.getObject('/Asti/'..side..'FootTarget')
        -- Joint chain from the hip down to the ankle:
        -- {hipYaw, hipRoll, hipPitch, knee, ankleRoll, anklePitch}
        local joints={}
        local h=sim.getObjectParent(tip)
        while h~=asti do
            if sim.getObjectType(h)==sim.sceneobject_joint then table.insert(joints,1,h) end
            h=sim.getObjectParent(h)
        end
        local foot=sim.getObjectParent(sim.getObjectParent(tip))
        legs[side]={tip=tip,target=target,joints=joints,foot=foot}
    end
    shapes={}
    for _,h in ipairs(sim.getObjectsInTree(asti,sim.sceneobject_shape)) do
        if sim.getObjectInt32Param(h,sim.shapeintparam_static)==0 then table.insert(shapes,h) end
    end
    nominal=getJointPositions()
    nominalFoot={left=sim.getObjectPose(legs.left.tip,asti),right=sim.getObjectPose(legs.right.tip,asti)}
    baseWorld0=sim.getObjectPose(asti,-1)

    ikEnv=simIK.createEnvironment()
    for _,side in ipairs({'left','right'}) do
        local L=legs[side]
        L.ikGroup=simIK.createGroup(ikEnv)
        simIK.setGroupCalculation(ikEnv,L.ikGroup,simIK.method_damped_least_squares,0.05,50)
        local _,simToIk=simIK.addElementFromScene(ikEnv,L.ikGroup,asti,L.tip,L.target,simIK.constraint_pose)
        L.ikBase=simToIk[asti]
        L.ikTarget=simToIk[L.target]
        L.ikTip=simToIk[L.tip]
        L.ikJoints={}
        for i,j in ipairs(L.joints) do L.ikJoints[i]=simToIk[j] end
    end
end

function sysCall_cleanup()
    simIK.eraseEnvironment(ikEnv)
end

function getInfo()
    local names={'hipYaw','hipRoll','hipPitch','knee','ankleRoll','anklePitch'}
    local mass=0
    for _,h in ipairs(shapes) do mass=mass+sim.getShapeMass(h) end
    return {jointNames=names,nominal=nominal,nominalFoot=nominalFoot,totalMass=mass,
            limits={left=jointLimits('left'),right=jointLimits('right')}}
end

-- Debug aid: call a helper and return its error message instead of a generic failure
function tryCall(name,...)
    local ok,res=pcall(_G[name],...)
    if ok then return {ok=true,result=res} end
    return {ok=false,error=tostring(res)}
end

function getLegJoints()
    return {left=legs.left.joints,right=legs.right.joints,leftFoot=legs.left.foot,rightFoot=legs.right.foot}
end

function jointLimits(side)
    local l={}
    for i,j in ipairs(legs[side].joints) do
        local cyclic,iv=sim.getJointInterval(j)
        l[i]={iv[1],iv[1]+iv[2]}
    end
    return l
end

function getJointPositions()
    local q={}
    for _,side in ipairs({'left','right'}) do
        q[side]={}
        for i,j in ipairs(legs[side].joints) do q[side][i]=sim.getJointPosition(j) end
    end
    return q
end

-- Whole-body center of mass, expressed in frame 'rel' (-1 = world)
function centerOfMass(rel)
    local m,c=0,{0,0,0}
    for _,h in ipairs(shapes) do
        local mi=sim.getShapeMass(h)
        local _,comM=sim.getShapeInertia(h)
        local p=sim.multiplyVector(sim.getObjectMatrix(h,rel),{comM[4],comM[8],comM[12]})
        for k=1,3 do c[k]=c[k]+mi*p[k] end
        m=m+mi
    end
    for k=1,3 do c[k]=c[k]/m end
    return c
end

-- Measured ZMP (= center of pressure) from the physics engine's foot contacts, in world frame.
-- Returns nil when no foot touches the ground.
function centerOfPressure()
    local sx,sy,fz=0,0,0
    for _,side in ipairs({'left','right'}) do
        local i=0
        while true do
            local objs,pt,f=sim.getContactInfo(sim.handle_all,legs[side].foot,i)
            if not objs or #objs==0 then break end
            -- f = {fx,fy,fz,tx,ty,tz}; sign depends on which object is listed first
            local fn=math.abs(f[3])
            sx=sx+pt[1]*fn; sy=sy+pt[2]*fn; fz=fz+fn
            i=i+1
        end
    end
    if fz<1e-6 then return nil end
    return {sx/fz,sy/fz,0}
end

-- Ideal IK for one leg: foot pose (x,y,z,qx,qy,qz,qw) relative to the Asti base frame.
-- Solved in a private IK world, so the scene is not touched. Returns joint angles or nil.
function solveLeg(side,footPose,seed)
    local L=legs[side]
    seed=seed or nominal[side]
    for i,j in ipairs(L.ikJoints) do simIK.setJointPosition(ikEnv,j,seed[i]) end
    simIK.setObjectPose(ikEnv,L.ikTarget,footPose,L.ikBase)
    local res=simIK.handleGroup(ikEnv,L.ikGroup)
    if res~=simIK.result_success then return nil end
    local q={}
    for i,j in ipairs(L.ikJoints) do q[i]=simIK.getJointPosition(ikEnv,j) end
    return q
end

-- Foot positions are given relative to the nominal stance (offset of the foot w.r.t. the pelvis),
-- foot orientation stays at the nominal one.
function solveLegsOffsets(dl,dr)
    local out={}
    for side,d in pairs({left=dl,right=dr}) do
        local p=nominalFoot[side]
        local pose={p[1]+d[1],p[2]+d[2],p[3]+d[3],p[4],p[5],p[6],p[7]}
        out[side]=solveLeg(side,pose,getJointPositions()[side]) or false
    end
    return out
end

-- Solve ideal IK for both feet offsets and send the result as joint targets.
-- Keeps the previous target for a leg whose IK fails.
function setFootOffsets(dl,dr)
    local q=solveLegsOffsets(dl,dr)
    for _,side in ipairs({'left','right'}) do
        if q[side] then
            for i,j in ipairs(legs[side].joints) do sim.setJointTargetPosition(j,q[side][i]) end
        end
    end
    return q
end

-- Same as setFootOffsets, but tilts the foot targets against the measured body tilt so the
-- soles stay level with the ground (a simple stabilizer; k=0 off, k=1 full compensation).
function setFootOffsetsLevel(dl,dr,k)
    local bwInv=sim.getMatrixInverse(sim.getObjectMatrix(asti,-1))
    local b0=sim.poseToMatrix(baseWorld0)
    local out={}
    for side,d in pairs({left=dl,right=dr}) do
        local p=nominalFoot[side]
        local nomPose={p[1]+d[1],p[2]+d[2],p[3]+d[3],p[4],p[5],p[6],p[7]}
        local level=sim.matrixToPose(sim.multiplyMatrices(bwInv,sim.multiplyMatrices(b0,sim.poseToMatrix(nomPose))))
        local pose=sim.interpolatePoses(nomPose,{nomPose[1],nomPose[2],nomPose[3],level[4],level[5],level[6],level[7]},k)
        local q=solveLeg(side,pose,getJointPositions()[side])
        if q then
            for i,j in ipairs(legs[side].joints) do sim.setJointTargetPosition(j,q[i]) end
        end
        out[side]=q or false
    end
    return out
end

function setLegTargets(qL,qR)
    for i,j in ipairs(legs.left.joints) do sim.setJointTargetPosition(j,qL[i]) end
    for i,j in ipairs(legs.right.joints) do sim.setJointTargetPosition(j,qR[i]) end
end

-- Everything a controller/logger needs for one step, in one call
function stepData()
    local cop=centerOfPressure()
    return {t=sim.getSimulationTime(),q=getJointPositions(),com=centerOfMass(-1),
            cop=cop or false,basePose=sim.getObjectPose(asti,-1),
            lFoot=sim.getObjectPose(legs.left.tip,-1),rFoot=sim.getObjectPose(legs.right.tip,-1)}
end

-- CoM relative to the pelvis (base frame) for given foot offsets, simulation stopped.
function comForFootOffsets(dl,dr)
    local q=solveLegsOffsets(dl,dr)
    if not q.left or not q.right then return false end
    for _,side in ipairs({'left','right'}) do
        for i,j in ipairs(legs[side].joints) do sim.setJointPosition(j,q[side][i]) end
    end
    local c=centerOfMass(asti)
    for _,side in ipairs({'left','right'}) do
        for i,j in ipairs(legs[side].joints) do sim.setJointPosition(j,nominal[side][i]) end
    end
    return c
end

-- Kinematic dataset generation (simulation must be stopped). For each sample, one foot offset
-- relative to the nominal stance is drawn uniformly from box {lo,hi}; the ideal IK solution
-- is applied to the scene to compute the whole-body CoM, then the robot is restored.
function sampleDataset(side,n,lo,hi,seedVal)
    math.randomseed(seedVal or 1)
    local X,Q,C,fails={}, {}, {}, 0
    local p=nominalFoot[side]
    local other=(side=='left') and 'right' or 'left'
    while #X<n do
        local d={}
        for k=1,3 do d[k]=lo[k]+(hi[k]-lo[k])*math.random() end
        local pose={p[1]+d[1],p[2]+d[2],p[3]+d[3],p[4],p[5],p[6],p[7]}
        local q=solveLeg(side,pose)
        if q then
            for i,j in ipairs(legs[side].joints) do sim.setJointPosition(j,q[i]) end
            table.insert(X,{pose[1],pose[2],pose[3]})
            table.insert(Q,q)
            table.insert(C,centerOfMass(asti))
        else
            fails=fails+1
            if fails>20*n then break end
        end
    end
    for i,j in ipairs(legs[side].joints) do sim.setJointPosition(j,nominal[side][i]) end
    return {foot=X,q=Q,com=C,fails=fails}
end
