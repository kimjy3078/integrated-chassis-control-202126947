function [deltaAdd, ctrlState] = ctrl_lateral(yawRateRef, yawRate, slipAngle, vx, ctrlState, CTRL, LIM, dt)
%CTRL_LATERAL Active-front-steering (AFS) and ESC yaw-moment controller.
%
%   The AFS path is a speed-scheduled PID on yaw-rate error.  Derivative
%   action is applied to the measured yaw rate instead of the error, which
%   prevents a derivative kick when the driver makes a steering step.  The
%   ESC path is intentionally dormant in normal cornering; it applies an
%   opposing yaw moment only when the body slip angle exceeds its stability
%   threshold.  This avoids braking a vehicle merely because it is turning.

    % --- Tunable design constants (vehicle-independent, not scenario IDs) ---
    BETA_THRESHOLD = deg2rad(1.5);  % below the A4 steady-state beta range
    BETA_HARD      = deg2rad(4.0);  % full stability-brake demand
    K_BETA         = 1.1e5;         % [Nm/rad] body-slip restoring gain
    K_YAWRATE      = 3.0e3;         % [Nm/(rad/s)] oversteer damping gain
    MAX_YAW_MOMENT = 7.5e3;         % [Nm] brake-based ESC authority
    % Common-mode braking consumed too much lateral tire capacity in DLC.
    % Keep its allocation path available, but let differential ESC braking
    % carry the stability intervention for this vehicle/tyre combination.
    MAX_STAB_BRAKE = 0;             % [Nm total] common-mode stability brake
    MAX_AFS_ANGLE  = min(0.12, 0.35 * LIM.MAX_STEER_ANGLE);

    % Outputs are initialized first so every control path is defined.
    deltaAdd = struct('steerAngle', 0, 'yawMoment', 0);

    % Robust state initialization (also permits calls from unit tests).
    if ~isfield(ctrlState, 'intError');    ctrlState.intError = 0; end
    if ~isfield(ctrlState, 'prevYawRate'); ctrlState.prevYawRate = yawRate; end
    if ~isfield(ctrlState, 'prevSteer');   ctrlState.prevSteer = 0; end
    if ~isfield(ctrlState, 'prevError');   ctrlState.prevError = 0; end

    dtSafe = max(dt, 1e-4);
    vxSafe = max(abs(vx), 3.0);

    % A yaw-rate command above mu*g/v is not physically achievable.  Keeping
    % a small margin prevents the AFS integrator from pursuing an infeasible
    % reference during high-speed lane changes.
    yawRateLimit = min(LIM.MAX_YAW_RATE, 0.90 * 9.81 / vxSafe);
    yawRateRefLimited = local_clip(yawRateRef, -yawRateLimit, yawRateLimit);
    errorYaw = yawRateRefLimited - yawRate;

    % High speed calls for less steering assistance.  The lower bound retains
    % useful authority in the 80--100 km/h benchmark cases.
    gainSchedule = local_clip(18.0 / vxSafe, 0.45, 1.10);

    % Derivative on measurement: no impulsive command at a driver step.
    yawRateDot = (yawRate - ctrlState.prevYawRate) / dtSafe;

    % Conservative integral limit.  CTRL.LAT.intMax is retained as the outer
    % user-facing limit, while 0.35 rad*s prevents a large parked integral.
    intLimit = min(abs(CTRL.LAT.intMax), 0.35);
    intCandidate = local_clip(ctrlState.intError + errorYaw * dtSafe, ...
                              -intLimit, intLimit);
    % The supplied nominal PID is intentionally softened in proportional and
    % integral action, then given more measured-rate damping.  This preserves
    % the fast A3 rise while removing the small overshoot/long settling tail.
    KpEff = 0.95 * CTRL.LAT.Kp;
    KiEff = 0.25 * CTRL.LAT.Ki;
    KdEff = 2.00 * CTRL.LAT.Kd;
    steerUnsat = gainSchedule * (KpEff * errorYaw + KiEff * intCandidate ...
                    - KdEff * yawRateDot);

    % Conditional integration is the anti-windup mechanism.  Integrate while
    % unsaturated, or when the present error unloads a saturated actuator.
    if abs(steerUnsat) <= MAX_AFS_ANGLE || sign(steerUnsat) ~= sign(errorYaw)
        ctrlState.intError = intCandidate;
    end
    steerUnsat = gainSchedule * (KpEff * errorYaw + KiEff * ctrlState.intError ...
                    - KdEff * yawRateDot);
    steerDesired = local_clip(steerUnsat, -MAX_AFS_ANGLE, MAX_AFS_ANGLE);

    % Respect the available road-wheel steering rate as well as angle limit.
    steerStep = LIM.MAX_STEER_RATE * dtSafe;
    steerRateLimited = local_clip(steerDesired, ...
        ctrlState.prevSteer - steerStep, ctrlState.prevSteer + steerStep);
    deltaAdd.steerAngle = local_clip(steerRateLimited, ...
                                     -LIM.MAX_STEER_ANGLE, LIM.MAX_STEER_ANGLE);

    % ESC: beta and yaw-rate damping act only in the direction of an incipient
    % spin.  Positive beta/yaw corresponds to a positive (CCW) restoring
    % demand, hence the leading minus sign below commands the opposing moment.
    betaExcess = max(abs(slipAngle) - BETA_THRESHOLD, 0);
    betaExcessSigned = sign(slipAngle) * betaExcess;
    yawRateExcessSigned = sign(slipAngle) * max(0, ...
        sign(slipAngle) * (yawRate - yawRateRefLimited));
    escSpeedSchedule = local_clip(vxSafe / 20.0, 0.25, 1.30);

    if vxSafe > 3.0 && betaExcess > 0
        yawMoment = -escSpeedSchedule * (K_BETA * betaExcessSigned + ...
                                          K_YAWRATE * yawRateExcessSigned);
        deltaAdd.yawMoment = local_clip(yawMoment, -MAX_YAW_MOMENT, MAX_YAW_MOMENT);

        % Differential braking corrects yaw; a bounded common brake demand
        % also lowers lateral acceleration and LTR when the vehicle is close
        % to its body-slip limit.  It is zero in normal A3/A4 cornering.
        severity = local_clip(betaExcess / (BETA_HARD - BETA_THRESHOLD), 0, 1);
        deltaAdd.stabilityBrake = MAX_STAB_BRAKE * severity;
    else
        deltaAdd.stabilityBrake = 0;
    end

    ctrlState.prevYawRate = yawRate;
    ctrlState.prevSteer = deltaAdd.steerAngle;
    ctrlState.prevError = errorYaw;
end

function y = local_clip(x, lowerBound, upperBound)
%LOCAL_CLIP Scalar/vector saturation helper.
    y = min(max(x, lowerBound), upperBound);
end
