## How to implement Vision.java

### Create a Limelight object: 

Constructor: Vision(HardwareMap hardwareMap, boolean redMode)

Required:
- redMode - which side is on
- hardwareMap
Make sure it is configured correctly hardware/config wise.

### Methods:
- start() - starts the limelight                  (ex. limelight.start();)
- stop() - stops the limelight                  (ex. limelight.stop();)
- getValues() - gets all values needed    (ex. limelight.getValues();)

### Specifics:
getValues(): no inputs

It returns a custom object called "Target" (within Vision class)

All values listed bellow are in (m) and are RELATIVE TO CAMERA

Target Includes Values:
- validINFO - whether limelight is working and has all requirements to get data
  - Method: .isValid();

- x - average x-coordinate of the 4 April tags 
  - (right/left of the target)
  - Method: .getX();

- y - average y-coordinate of the 4 April tags 
  - (up/down of the target)
  - Method: .getY();

- z - average z-coordinate of the 4 April tags 
  - (forward/backward of the target)
  - Method: .getZ();

- distance - average 3D distance of the 4 April tags
  - Method: .getDistance();

- bearingAngle - average horizontal angle to target
  - Method: .getBearingAngle();

- numOfTags - number of usable April tags detected on limelight
  - Method: .getNumOfTags();

- verticalAngle - offset to see what angle the limelight is placed at
  - Method: .getCameraPitch();

### How to use values:
- bearingAngle - use angle to know how much to rotate turret to correct heading (like PID)
- distance - Can be used to compare to pre-rotation turret (distance should be lower after rotation)
- z, y - can be used to calculate how far to shoot through kinematics


### Measurements Required:

You need to obtain offset measurements, these will be plugged into the Vision class directly:
- offsetX - horizontal distance from limelight to center of turret
- offsetY - vertical distance from ground to limelight
- offsetZ - forward distance from limelight to center of turret
- distanceToGoalY - height from April tags to Hive Center

### Important things to note when using:

Currently:
- Bot should only use turret when all 4 April tags are visible
- Vision.java does not contain any motor commands for rotating
- 3D distance uses the x value meaning it needs to be re-calculated when the x-difference is ~0
- Add limits to the turret rotation, because of cables it cannot rotate 360 degrees
- When validINFO is false make turret rotate to an angle/lock it in place

---

end of page:





    

