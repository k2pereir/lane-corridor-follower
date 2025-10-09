import pybullet as p 
import pybullet_data 
import time

physicsClient = p.connect(p.GUI)
p.setAdditionalSearchPath(pybullet_data.getDataPath())
p.setGravity(0,0,-10)
planeId = p.loadURDF("plane.urdf")
startPos = [0,0,1]

#box dimensions 
box_half_extents = [0.2, 0.2, 0.2]
box_collision_shape = p.createCollisionShape(p.GEOM_BOX, halfExtents=box_half_extents)
box_visual_shape = p.createVisualShape(p.GEOM_BOX, halfExtents=box_half_extents, rgbaColor=[0.25,0.09,0.3,1])

#lane params 
num_boxes = 100
spacing = 0.1 
lane_length = num_boxes * spacing
lane_width = 2.0
wall_offset = lane_width / 2

for i in range(num_boxes): 
    x = i * spacing
    y_left = -wall_offset
    y_right = wall_offset
    z = box_half_extents[2]
    p.createMultiBody(baseMass=0, baseCollisionShapeIndex=box_collision_shape, baseVisualShapeIndex=box_visual_shape, basePosition=[x, y_left, z])
    p.createMultiBody(baseMass=0, baseCollisionShapeIndex=box_collision_shape, baseVisualShapeIndex=box_visual_shape, basePosition=[x, y_right, z])

#adding the box 
box = p.createMultiBody(baseMass=1, baseCollisionShapeIndex=box_collision_shape, baseVisualShapeIndex=box_visual_shape, basePosition=[0,0,0.2])
p.resetBaseVelocity(box, linearVelocity=[0.5,0,0])

while True: 
    #right now, the lane centerline is at y = 0 so to find the cross-track error it's just the y pos of the box
    box_pos, box_orientation = p.getBasePositionAndOrientation(box)
    cross_track_error = box_pos[1]
    print(f"Cross-track error: {cross_track_error}")

    #proportional control corrects the box based on the cross track error 
    k_p = 10
    correction = -k_p * cross_track_error 
    p.resetBasePositionAndOrientation(box, [box_pos[0], box_pos[1], 0.2], box_orientation)
    p.resetBaseVelocity(box, linearVelocity=[0.5, correction, 0])
    p.stepSimulation()
    time.sleep(1./240.)