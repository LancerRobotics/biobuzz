package org.firstinspires.ftc.teamcode.subsystems;
import org.firstinspires.ftc.teamcode.config.lancersBotConfig;

// All things needed to get distance from vision
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;

// Mapping code to physical limelight hardware
import com.qualcomm.robotcore.hardware.HardwareMap;

// Other FTC classes
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.Telemetry;

// List to store all aprilTag id currently visible to the camera, we use this instead of arraylists
// because getFiducialResults is a list itself
import java.util.List;

public class Vision {

    // Telemetry Set Up
    private String status = "NOT INITIALIZED";

    // Target Return Object
    public static class Target{

        private final double x; // Right to left
        private final double y; // Up to Down
        private final double z; // Forward to Backward
        private final double distance; // 3D distance to target
        private final double bearingAngle; // horizontal angle from camera to target
        private final boolean validINFO; // check whether information is valid/can be used
        private final int numOfTags; // Number of April Tags currently available: for telemetry
        private final double cameraPitch; // angle of the limelight starting from 90 degrees

        // Setting up all information
        public Target(double x, double y, double z, double distance, double angle, int tagNum, double pitch){
            this.validINFO = true;
            this.x = x;
            this.y = y;
            this.z = z;
            this.distance = distance;
            this.bearingAngle = angle;
            this.numOfTags = tagNum;
            this.cameraPitch = pitch;
        }

        // Empty Constructor for "null" cases
        public Target(int tagNum){
            this.validINFO = false;
            this.x = 0;
            this.y = 0;
            this.z = 0;
            this.distance = 0;
            this.bearingAngle = 0;
            this.numOfTags = tagNum;
            this.cameraPitch = 0;
        }

        // Getter methods
        public boolean isValid() {
            return validINFO;
        }
        public double getDistance() {
            return distance;
        }
        public double getY() {
            return y;
        }
        public double getX() {
            return x;
        }
        public double getZ() {
            return z;
        }
        public double getBearingAngle() {
            return bearingAngle;
        }
        public int getNumOfTags() {
            return numOfTags;
        }
        public double getCameraPitch() {
            return cameraPitch;
        }
    }

    // Create a limelight object
    private Limelight3A limelight; // not final as it can be changed to null
    private final boolean redMode;

    public Vision(HardwareMap hardwareMap, boolean redMode){
        this.redMode = redMode;
        try {
            limelight = hardwareMap.get(Limelight3A.class, lancersBotConfig.LIMELIGHT);
            limelight.setPollRateHz(100);
            limelight.pipelineSwitch(0);
            status = "Limelight Initialized";
        }
        catch(IllegalArgumentException e){
            limelight = null;
            status = "No Limelight Found";
        }
        catch(Exception e){
            limelight = null;
            status = "Something went wrong";
        }
    }

    // Different aprilTag ids on each team
    // public final boolean redMode = true;
    // Offsets - in meters
    private final double offsetX = 0; // Pos is right, Neg is left
    private final double offsetY = 0; // Pos is upward, Neg is downward
    private final double offsetZ = 0; // Pos is forward, Neg is backward
    private final double distanceToGoalY = 0; // Height difference between april tags and hive
    /** Camera pitch above turret's horizontal plane (start measuring from flat).
     * Positive = pointing upward.
     * Negative = pointing downward. **/
    private final double cameraPitchDegrees = 30;

    // Start the Limelight
    public void start() {
        if(limelight != null){limelight.start(); status = "limelight Polling";}
    }

    // Get Distance
    public Target getValues(){

        // Checks if limelight exists
        if(limelight == null){return new Target(-1);}

        // Create vision object
        LLResult result = limelight.getLatestResult(); // Gets the latest result from the Limelight.

        // Checks if there is no april tags spotted
        if(result == null || !result.isValid()){return new Target(-1);}

        // Making list of all the tags
        List<LLResultTypes.FiducialResult> aprilTags = result.getFiducialResults();
        if(aprilTags == null){return new Target(-1);} // Invalid Camera
        if(aprilTags.isEmpty()){return new Target(0);} // Valid Camera but no April Tags

        double totalX = 0;
        double totalY = 0;
        double totalZ = 0;
        double bearingAngle = 0;
        int idCounter = 0;

        for(LLResultTypes.FiducialResult tag : aprilTags){
            // Checking if the Tag is our teams
            if(redMode){
                if(tag.getFiducialId() < 30 || tag.getFiducialId() > 37){
                    continue;
                }
            }
            else{
                if(tag.getFiducialId() < 38 || tag.getFiducialId() > 45){
                    continue;
                }
            }
            Pose3D tagPose = tag.getTargetPoseCameraSpace();

            // Check if there's anything being scanned
            if(tagPose == null){continue;}

            // Adding its coordinates to the total to find the average
            Position position = tagPose.getPosition();
//            totalX += position.x;
//            totalY += (position.y) * Math.cos(Math.toRadians(cameraPitchDegrees)) - (position.z) * Math.sin(Math.toRadians(cameraPitchDegrees));
//            totalZ += (position.y) * Math.sin(Math.toRadians(cameraPitchDegrees)) + (position.z) * Math.cos(Math.toRadians(cameraPitchDegrees));
//            idCounter++;
            // rotated 90 degrees;
            totalX += -position.y;
            totalY += position.x * Math.cos(Math.toRadians(cameraPitchDegrees)) - position.z * Math.sin(Math.toRadians(cameraPitchDegrees));
            totalZ += position.x * Math.sin(Math.toRadians(cameraPitchDegrees)) + position.z * Math.cos(Math.toRadians(cameraPitchDegrees));
            idCounter++;
        }

        // Check if no April tags were found and if not all 4 tags are visible
        // TODO - Add partial aprilTag support: ex. only 3 or 2 April tags visible
        if(idCounter != 4){
            return new Target(idCounter);
        }

        // Find Averaged position values
        double averageX = totalX / idCounter + offsetX;
        // negative because normal y Pos value is downward
        double averageY = totalY / idCounter - offsetY - distanceToGoalY;
        double averageZ = totalZ / idCounter + offsetZ; // forward to backward

        // Find Averaged distance
        double distanceToTag = find3DDistance(
                averageX,
                averageY,
                averageZ
        );

        // Find Bearing Angle
        bearingAngle = Math.toDegrees(Math.atan2(averageX, averageZ));

        return new Target(
                averageX,
                averageY,
                averageZ,
                distanceToTag,
                bearingAngle,
                idCounter,
                cameraPitchDegrees
        );

    }

    // Stop the limelight
    public void stop(){
        if(limelight != null){limelight.stop(); status = "Limelight Stopped";}
    }

    // Calculate 3D distance to AprilTag + offsets (3D Pythagorean theorem)
    public static double find3DDistance(double x, double y, double z){
        return Math.pow(Math.pow(x, 2) + Math.pow(y, 2) + Math.pow(z, 2), 0.5);
    }

    // Adding telemetry
    public void addTelemetry(Telemetry telemetry, Target target){
        telemetry.addData("Status: ", status);
        telemetry.addData("Data Pass?: ", target.isValid());
        if(!target.isValid()){telemetry.addData("Num Of Our Tags Usable: ", "N/A");}
        if(target.getNumOfTags() > -1){ // only displays values if data/camera is valid
            telemetry.addData("Num Of Our Tags Usable: ", target.getNumOfTags());
            if(target.isValid()) {
                telemetry.addData("Distance to Hive: ", "%.4f", target.getDistance());
                telemetry.addData("Bearing angle to Hive: ", "%.2f°", target.getBearingAngle());
                telemetry.addData("Vertical angle of limelight: ", "%.2f°", target.getCameraPitch());
                telemetry.addData("TargetX (m): ", "%.4f", target.getX());
                telemetry.addData("TargetY (m): ", "%.4f", target.getY());
                telemetry.addData("TargetZ (m): ", "%.4f", target.getZ());
            }
        }
    }
}
