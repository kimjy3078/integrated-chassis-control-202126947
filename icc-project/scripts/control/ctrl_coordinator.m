function actuatorCmd = ctrl_coordinator(latCmd, lonCmd, verCmd, vx, VEH, CTRL, LIM)
%CTRL_COORDINATOR Allocate AFS, brake and CDC commands to four actuators.
%
%   Brake torque is an increment in run_icc_scenario: the runner adds this
%   vector to its scenario brake command and then applies the physical [0,
%   MAX_BRAKE_TRQ] limit.  Positive entries request additional braking for
%   ESC/overspeed control; negative entries are reserved for per-wheel ABS
%   release.  This convention is required by the supplied runner interface.

    %#ok<INUSD> vx and CTRL are retained in the prescribed public interface.

    % --- AFS and CDC pass-through with physical limits ---
    steerRequest = local_field(latCmd, 'steerAngle', 0);
    actuatorCmd.steerAngle = local_clip(steerRequest, ...
        -LIM.MAX_STEER_ANGLE, LIM.MAX_STEER_ANGLE);

    damping = verCmd(:);
    if numel(damping) ~= 4; damping = 1500 * ones(4,1); end
    actuatorCmd.dampingCoeff = local_clip(damping, CTRL.VER.cMin, CTRL.VER.cMax);

    % --- Longitudinal force allocation: 60:40 front/rear braking bias ---
    forceRequest = local_field(lonCmd, 'Fx_total', 0);
    brakeLongitudinal = zeros(4,1);
    if forceRequest < 0
        totalBrakeTorque = -forceRequest * VEH.rw;
        brakeLongitudinal = [0.30; 0.30; 0.20; 0.20] * totalBrakeTorque;
    end

    % --- ESC yaw-moment allocation ---
    % A positive yaw moment is made with added braking on the left wheels;
    % negative yaw moment uses the right wheels.  The conversion explicitly
    % includes tire radius and half-track, so it reconstructs the requested
    % moment in the 14-DOF plant (M = Fx * halfTrack).
    yawMoment = local_field(latCmd, 'yawMoment', 0);
    yawBrake = zeros(4,1);
    frontShare = 0.60;
    rearShare = 1 - frontShare;
    halfTrackF = max(VEH.track_f / 2, 0.1);
    halfTrackR = max(VEH.track_r / 2, 0.1);
    if yawMoment >= 0
        yawBrake(1) = yawMoment * frontShare * VEH.rw / halfTrackF; % FL
        yawBrake(3) = yawMoment * rearShare  * VEH.rw / halfTrackR; % RL
    else
        yawBrake(2) = -yawMoment * frontShare * VEH.rw / halfTrackF; % FR
        yawBrake(4) = -yawMoment * rearShare  * VEH.rw / halfTrackR; % RR
    end

    % During a large body-slip event, differential braking alone may correct
    % yaw without reducing the excessive lateral acceleration.  This shared
    % 60:40 brake component is requested only by ctrl_lateral's stability
    % monitor and is therefore inactive in ordinary steady-state cornering.
    stabilityBrake = local_field(latCmd, 'stabilityBrake', 0);
    stabilityBrake = local_clip(stabilityBrake, 0, 4 * LIM.MAX_BRAKE_TRQ);
    brakeStability = [0.30; 0.30; 0.20; 0.20] * stabilityBrake;

    % ABS release is kept separate until after ESC allocation so wheel-level
    % lock protection has priority over an otherwise infeasible brake demand.
    brakeRelease = local_field(lonCmd, 'brakeRelease', zeros(4,1));
    brakeRelease = brakeRelease(:);
    if numel(brakeRelease) ~= 4; brakeRelease = zeros(4,1); end
    brakeRelease = local_clip(brakeRelease, 0, LIM.MAX_BRAKE_TRQ);

    brakeDelta = brakeLongitudinal + yawBrake + brakeStability - brakeRelease;
    actuatorCmd.brakeTorque = local_clip(brakeDelta, ...
        -LIM.MAX_BRAKE_TRQ, LIM.MAX_BRAKE_TRQ);
end

function value = local_field(s, fieldName, defaultValue)
%LOCAL_FIELD Get a struct field without requiring optional controller fields.
    if isstruct(s) && isfield(s, fieldName)
        value = s.(fieldName);
    else
        value = defaultValue;
    end
end

function y = local_clip(x, lowerBound, upperBound)
%LOCAL_CLIP Scalar/vector saturation helper.
    y = min(max(x, lowerBound), upperBound);
end
