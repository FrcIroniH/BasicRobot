package frc.util;

import com.pathplanner.lib.config.PIDConstants;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.trajectory.TrapezoidProfile;

public class PIDFGains {
    private final double _kP, _kI, _kD, _kF, _tolerance, _iZone, _Period, _maxVelocity, _maxAcceleration;

    public PIDFGains(double kP, double kI, double kD, double kF, double tolerance, double iZone) {
      this._kP = kP;
      this._kI = kI;
      this._kD = kD;
      this._kF = kF;
      this._tolerance = tolerance;
      this._iZone = iZone;
      this._maxAcceleration = 0;
      this._maxVelocity = 0;
      this._Period = 0.02;
    }

    public PIDFGains(double kP, double kI, double kD, double kF, double tolerance, double iZone, double period) {
      this._kP = kP;
      this._kI = kI;
      this._kD = kD;
      this._kF = kF;
      this._tolerance = tolerance;
      this._iZone = iZone;
      this._maxAcceleration = 0;
      this._maxVelocity = 0;
      this._Period = period;
    }

    public PIDFGains(double kP, double kI, double kD) {
      this._kP = kP;
      this._kI = kI;
      this._kD = kD;
      this._kF = 0;
      this._tolerance = Double.POSITIVE_INFINITY;
      this._iZone = 0;
      this._maxAcceleration = 0;
      this._maxVelocity = 0;
      this._Period = 0.02;
    }

    public PIDFGains(double kP, double kI, double kD, double kF) {
      this._kP = kP;
      this._kI = kI;
      this._kD = kD;
      this._kF = kF;
      this._tolerance = 0;
      this._iZone = 0;
      this._maxAcceleration = 0;
      this._maxVelocity = 0;
      this._Period = 0.02;
    }

    public PIDFGains(double kP, double kI, double kD, double maxVelocity, double maxAcceleration) {
      this._kP = kP;
      this._kI = kI;
      this._kD = kD;
      this._kF = 0;
      this._tolerance = 0;
      this._iZone = 0;
      this._maxVelocity = maxVelocity;
      this._maxAcceleration = maxAcceleration;
      this._Period = 0.02;
    }

    public PIDFGains(double kP, double kI, double kD, double kF, double tolerance, double iZone, double maxVelocity, double maxAcceleration) {
      this._kP = kP;
      this._kI = kI;
      this._kD = kD;
      this._kF = kF;
      this._tolerance = tolerance;
      this._iZone = iZone;
      this._maxVelocity = maxVelocity;
      this._maxAcceleration = maxAcceleration;
      this._Period = 0.02;
    }

    public PIDFGains(double kP, double kI, double kD, double kF, double tolerance, double iZone, double period, double maxVelocity, double maxAcceleration) {
      this._kP = kP;
      this._kI = kI;
      this._kD = kD;
      this._kF = kF;
      this._tolerance = tolerance;
      this._iZone = iZone;
      this._maxVelocity = maxVelocity;
      this._maxAcceleration = maxAcceleration;
      this._Period = period;
    }

    public double getMaxVelocity() {
      return _maxVelocity;
    }

    public double getMaxAcceleration() {
      return _maxAcceleration;
    }

    public double getIZone() {
        return _iZone;
    }

    public double getP() {
      return this._kP;
    }

    public double getI() {
      return this._kI;
    }

    public double getD() {
      return this._kD;
    }

    public double getF() {
      return this._kF;
    }

    public double getTolerance() {
      return this._tolerance;
    }

    public static PIDFGains fromController(PIDController controller) {
      return new PIDFGains(controller.getP(), controller.getI(), controller.getD());
    }

    public PIDConstants createPIDConstants(){
      return new PIDConstants(_kP, _kI, _kD, Double.POSITIVE_INFINITY);
    }

    public PIDController createPIDController() {
      var controller = new PIDController(_kP, _kI, _kD, _Period);
      controller.setTolerance(_tolerance);
      controller.setIZone(_iZone);
      return controller;
    }

    public ProfiledPIDController createProfiledPIDController() {
      var controller = new ProfiledPIDController(_kP, _kI, _kD, new TrapezoidProfile.Constraints(_maxVelocity , _maxAcceleration), _Period);
      controller.setTolerance(_tolerance);
      controller.setIZone(_iZone);
      return controller;
    }

    // Used by MarinersController.runController to detect gains changed from the dashboard during
    // live PID tuning, so every gain must take part in the comparison.
    @Override
    public boolean equals(Object gains){
      if (this == gains) return true;
      if (!(gains instanceof PIDFGains pidGains)) return false;

      return pidGains._kP == this._kP &&
        pidGains._kI == this._kI &&
        pidGains._kD == this._kD &&
        pidGains._kF == this._kF &&
        pidGains._tolerance == this._tolerance;
    }

    @Override
    public int hashCode() {
      return java.util.Objects.hash(_kP, _kI, _kD, _kF, _tolerance);
    }
  }
