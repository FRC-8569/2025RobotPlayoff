package frc.robot.Elevator;

public class Constants {
    public static final int LeftID = 50;
    public static final int RightID = 51;
    public static final int ShooterID = 52;

    public static final double PositionConvertionFactor = 3.41*Math.PI;
    public static final double VelocityConvertionFactor = PositionConvertionFactor/60;

    public static final double[] PID = {0.255, 0, 0.05, 1.0/473};

    public enum ReefHeight{
        L0(0), //Intake Mode
        L1(102), //102
        L2(150),
        L3(214);

        private double height;
        private ReefHeight(double height){
            this.height = height;
        }

        public double getHeight(){
            return height;
        }

        public ReefHeight next(){
            if(this.height == L1.getHeight()) return L2;
            else if(this.height == L2.getHeight()) return L3;
            else if(this.height == L3.getHeight()) return L1;
            else if(this.height == L0.getHeight()) return L1;
            else return null;
        }

        @Override
        public String toString(){
            if (height == L0.getHeight()) {
                return "L0";
            }else if(height == L1.getHeight()){
                return "L1";
            }else if(height == L2.getHeight()){
                return "L2";
            }else{
                return "L3";
            }
        }
    }
}
