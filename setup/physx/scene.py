"""Editable Z-up OVPhysX input scenes, expressed in metres, kilograms and seconds.

Design derived from the NVIDIA mixed-drive example:
https://github.com/NVIDIA-Omniverse/PhysX/blob/ovphysx-0.8.1/ovphysx/tests/data/vehicle_read_write.usda
The installed stock sample is also run unmodified. This generator uses its
DriveBasic/attachment scheme with project axes, rear drive and separate axles.
"""
import numpy as np


WHEELS = ("FL", "FR", "RL", "RR")
WB = 3.725
COM = np.array([1.70, 0.0, 0.290])
HUB = np.array([[WB, .814, .327410], [WB, -.814, .327410],
                [0., .772, .326835], [0., -.772, .326835]])
RADIUS = HUB[:,2]
WIDTH = np.array([.305, .305, .405, .405])
G = 9.81
MASS = 815.0
FRONT = COM[0]/WB
REST_MASS = MASS * .5 * np.array([FRONT, FRONT, 1-FRONT, 1-FRONT])
STIFFNESS = np.array([185000.,185000.,220000.,220000.])
TRAVEL = .085
STATIC = REST_MASS * G / STIFFNESS
MAX_STEER = .48
PEAK = 5200.0
BRAKES = np.array([4400.,4400.,3500.,3500.])
WHEEL_MOI = np.array([1.15,1.15,1.42,1.42])
WHEEL_DAMP = .045


def vec(v):
    return "(" + ", ".join(f"{float(x):.10g}" for x in v) + ")"


def header(hz, vehicle=False, cuda=False):
    schemas = '"PhysxSceneAPI"' + (', "PhysxVehicleContextAPI"' if vehicle else '')
    axes = """
        uniform token physxVehicleContext:longitudinalAxis = "posX"
        uniform token physxVehicleContext:verticalAxis = "posZ"
        uniform token physxVehicleContext:updateMode = "velocityChange" """ if vehicle else ""
    return f"""#usda 1.0
(
    defaultPrim = "World"
    metersPerUnit = 1
    kilogramsPerUnit = 1
    timeCodesPerSecond = {hz}
    upAxis = "Z"
)
def Xform "World"
{{
    def PhysicsScene "PhysicsScene" (prepend apiSchemas = [{schemas}])
    {{
        vector3f physics:gravityDirection = (0, 0, -1)
        float physics:gravityMagnitude = {G}
        uint physxScene:timeStepsPerSecond = {hz}
        bool physxScene:enableGPUDynamics = {str(cuda).lower()}
        uniform token physxScene:broadphaseType = "{'GPU' if cuda else 'MBP'}"{axes}
    }}
"""


def sphere_scene(hz, cuda):
    return header(hz, cuda=cuda) + """
    def Plane "Floor" (prepend apiSchemas = ["PhysicsCollisionAPI"])
    {
        uniform token axis = "Z"
    }
    def Sphere "Ball" (
        prepend apiSchemas = ["PhysicsCollisionAPI", "PhysicsRigidBodyAPI", "PhysicsMassAPI"]
    )
    {
        double radius = 0.25
        float physics:mass = 1
        double3 xformOp:translate = (0, 0, 2)
        uniform token[] xformOpOrder = ["xformOp:translate"]
    }
}
"""


def surface(path, origin):
    if path is None:
        return """
    def Plane "Road" (prepend apiSchemas = ["PhysicsCollisionAPI", "MaterialBindingAPI"])
    {
        uniform token axis = "Z"
        rel material:binding:physics = </World/Asphalt>
    }
"""
    with np.load(path) as f:
        p = f["points"].astype(np.float64) - origin
        tri = f["indices"].reshape(-1,3)
    if (not np.isfinite(p).all() or tri.min() < 0 or tri.max() >= len(p)
            or not np.issubdtype(tri.dtype,np.integer)):
        raise ValueError("Invalid drivable mesh")
    xyz = ", ".join(vec(a) for a in p)
    counts = ", ".join(["3"]*len(tri))
    indices = ", ".join(map(str,tri.ravel()))
    return f"""
    def Mesh "Road" (
        prepend apiSchemas = ["PhysicsCollisionAPI", "PhysicsMeshCollisionAPI", "MaterialBindingAPI"]
    )
    {{
        uniform token physics:approximation = "none"
        uniform token subdivisionScheme = "none"
        bool physics:collisionEnabled = 1
        rel material:binding:physics = </World/Asphalt>
        point3f[] points = [{xyz}]
        int[] faceVertexCounts = [{counts}]
        int[] faceVertexIndices = [{indices}]
    }}
"""


def axle(i):
    front = i == 0
    key = "Front" if front else "Rear"
    return f"""
    def Scope "{key}Wheel" (prepend apiSchemas = ["PhysxVehicleWheelAPI"])
    {{
        float physxVehicleWheel:dampingRate = {WHEEL_DAMP}
        float physxVehicleWheel:mass = {13 if front else 15}
        float physxVehicleWheel:moi = {WHEEL_MOI[i]}
        float physxVehicleWheel:radius = {RADIUS[i]}
        float physxVehicleWheel:width = {WIDTH[i]}
    }}
    def Scope "{key}Tire" (prepend apiSchemas = ["PhysxVehicleTireAPI"])
    {{
        float physxVehicleTire:camberStiffness = 0
        rel physxVehicleTire:frictionTable = </World/Grip>
        float2[] physxVehicleTire:frictionVsSlipGraph = [(0, 1), (0.1, 1), (1, 0.91)]
        float2 physxVehicleTire:lateralStiffnessGraph = (2.4, {125000 if front else 151000})
        float physxVehicleTire:longitudinalStiffness = {128000 if front else 142000}
    }}
    def Scope "{key}Suspension" (prepend apiSchemas = ["PhysxVehicleSuspensionAPI"])
    {{
        float physxVehicleSuspension:springDamperRate = {7100 if front else 8250}
        float physxVehicleSuspension:springStrength = {STIFFNESS[i]}
        float physxVehicleSuspension:travelDistance = {TRAVEL}
    }}
"""


def attachment(i, raw=False):
    axle_id = "Front" if i < 2 else "Rear"
    hub = HUB[i] - COM
    # The attachment starts at full compression. Its neutral centre sits
    # TRAVEL-static_sag below the frame. Apply tire forces at ground level.
    top = hub + [0, 0, TRAVEL - STATIC[i]]
    control_api = ', "PhysxVehicleWheelControllerAPI"' if raw else ''
    control = """
            float physxVehicleWheelController:brakeTorque = 0
            float physxVehicleWheelController:driveTorque = 0
            float physxVehicleWheelController:steerAngle = 0""" if raw else ""
    return f"""
        def Xform "{WHEELS[i]}" (
            prepend apiSchemas = ["PhysxVehicleWheelAttachmentAPI", "PhysxVehicleSuspensionComplianceAPI"{control_api}]
        )
        {{{control}
            float4[] physxVehicleSuspensionCompliance:suspensionForceAppPoint = [(0, 0, 0, {-top[2]})]
            float4[] physxVehicleSuspensionCompliance:tireForceAppPoint = [(0, 0, 0, {-COM[2]-top[2]})]
            float2[] physxVehicleSuspensionCompliance:wheelCamberAngle = []
            float2[] physxVehicleSuspensionCompliance:wheelToeAngle = []
            rel physxVehicleWheelAttachment:collisionGroup = </World/QueryGroup>
            int physxVehicleWheelAttachment:index = {i}
            rel physxVehicleWheelAttachment:suspension = </World/{axle_id}Suspension>
            quatf physxVehicleWheelAttachment:suspensionFrameOrientation = (1, 0, 0, 0)
            point3f physxVehicleWheelAttachment:suspensionFramePosition = {vec(top)}
            vector3f physxVehicleWheelAttachment:suspensionTravelDirection = (0, 0, -1)
            rel physxVehicleWheelAttachment:tire = </World/{axle_id}Tire>
            rel physxVehicleWheelAttachment:wheel = </World/{axle_id}Wheel>
            float3 xformOp:translate = {vec(hub)}
            uniform token[] xformOpOrder = ["xformOp:translate"]
        }}
"""


def car(number, p, yaw, raw=False):
    # The flat demo passes a yaw. Race starts can provide a full wxyz
    # quaternion to align the chassis with the graded approach.
    q = [np.cos(.5*yaw), 0., 0., np.sin(.5*yaw)] if np.ndim(yaw) == 0 else yaw
    managed_api = '' if raw else """, "PhysxVehicleControllerAPI", "PhysxVehicleBrakesAPI:brakes0",
            "PhysxVehicleBrakesAPI:brakes1", "PhysxVehicleSteeringAPI",
            "PhysxVehicleMultiWheelDifferentialAPI" """
    controller = "rel physxVehicle:drive = None" if raw else f"""rel physxVehicle:drive = </World/RearDrive>
        float physxVehicleBrakes:brakes0:maxBrakeTorque = {BRAKES[0]}
        int[] physxVehicleBrakes:brakes0:wheels = [0, 1]
        float physxVehicleBrakes:brakes1:maxBrakeTorque = {BRAKES[2]}
        int[] physxVehicleBrakes:brakes1:wheels = [2, 3]
        float physxVehicleController:accelerator = 0
        float physxVehicleController:brake0 = 0
        float physxVehicleController:brake1 = 0
        float physxVehicleController:steer = 0
        int physxVehicleController:targetGear = 1
        float[] physxVehicleMultiWheelDifferential:torqueRatios = [0.5, 0.5]
        int[] physxVehicleMultiWheelDifferential:wheels = [2, 3]
        float physxVehicleSteering:maxSteerAngle = {MAX_STEER}
        int[] physxVehicleSteering:wheels = [0, 1]"""
    return f"""
    def Xform "Car{number}" (
        prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI", "PhysxRigidBodyAPI",
            "PhysxVehicleAPI"{managed_api}]
    )
    {{
        point3f physics:centerOfMass = (0, 0, 0)
        float3 physics:diagonalInertia = (255, 1200, 1340)
        float physics:mass = {MASS}
        quatf physics:principalAxes = (1, 0, 0, 0)
        bool physics:kinematicEnabled = 0
        bool physxRigidBody:disableGravity = 1
        float physxRigidBody:sleepThreshold = 0
        float physxRigidBody:stabilizationThreshold = 0
        float physxRigidBody:linearDamping = 0
        float physxRigidBody:angularDamping = 0.015
        {controller}
        int physxVehicle:highForwardSpeedSubStepCount = 6
        int physxVehicle:lowForwardSpeedSubStepCount = 24
        float physxVehicle:minActiveLongitudinalSlipDenominator = 7
        float physxVehicle:minLateralSlipDenominator = 2
        float physxVehicle:minPassiveLongitudinalSlipDenominator = 8
        float physxVehicle:subStepThresholdLongitudinalSpeed = 21
        uniform token physxVehicle:suspensionLineQueryType = "raycast"
        bool physxVehicle:vehicleEnabled = 1
        quatf xformOp:orient = {vec(q)}
        float3 xformOp:translate = {vec(p)}
        uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:orient"]
        {''.join(attachment(i,raw) for i in range(4))}
    }}
"""


def vehicles(hz, numbers, positions, yaw, road=None, origin=0, mu=1.95, raw=False):
    return (header(hz, vehicle=True) + f"""
    def PhysicsCollisionGroup "QueryGroup" {{}}
    def PhysicsCollisionGroup "RoadGroup"
    {{
        prepend rel collection:colliders:includes = </World/Road>
    }}
    def Material "Asphalt" (prepend apiSchemas = ["PhysicsMaterialAPI", "PhysxMaterialAPI"])
    {{
        float physics:dynamicFriction = 0.8
        float physics:staticFriction = 0.95
        float physics:restitution = 0
    }}
    def PhysxVehicleTireFrictionTable "Grip"
    {{
        float[] frictionValues = [{mu}]
        rel groundMaterials = </World/Asphalt>
    }}
    def Scope "RearDrive" (prepend apiSchemas = ["PhysxVehicleDriveBasicAPI"])
    {{
        float physxVehicleDriveBasic:peakTorque = {PEAK}
    }}
""" + surface(road, origin) + axle(0) + axle(2)
            + "".join(car(n,p-origin,a,raw) for n,p,a in zip(numbers,positions,yaw)) + "}\n")
