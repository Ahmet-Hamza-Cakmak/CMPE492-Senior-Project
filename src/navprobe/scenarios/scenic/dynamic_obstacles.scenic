# The layout and static objects are already fixed. Scenic samples initial
# cylinder centres and travel angles; MuJoCo executes bounce motion separately.
import math
param placement_region = None
param object_count = 0
param radius = 0.25
param object_height = 0.5
param gap = 0.1
param acceptable = None
param motion_type = "bounce"
available = globalParameters.placement_region
count = globalParameters.object_count
agentRadius = globalParameters.radius
agentHeight = globalParameters.object_height
gap = globalParameters.gap
isAcceptable = globalParameters.acceptable
workspace = Workspace(available)

class MovingCylinder(Object):
    travelAngle: 0
    motionType: "bounce"

agents = []
for i in range(count):
    motion = Uniform("bounce", "go-stop") if globalParameters.motion_type == "mixed" else globalParameters.motion_type
    agent = new MovingCylinder in available,
        with width 2 * agentRadius,
        with length 2 * agentRadius,
        with height agentHeight,
        with travelAngle Range(-math.pi, math.pi),
        with motionType motion,
        facing 0 deg
    agents.append(agent)

for i in range(len(agents)):
    for j in range(i):
        require (distance from agents[i] to agents[j]) >= 2 * agentRadius + gap
require isAcceptable(agents)
