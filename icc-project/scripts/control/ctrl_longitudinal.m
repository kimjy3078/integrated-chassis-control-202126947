function [forceCmd, ctrlState] = ctrl_longitudinal(vxRef, vx, ax, ctrlState, CTRL, LIM, dt)
%CTRL_LONGITUDINAL Longitudinal PI controller with per-wheel ABS release.
%
%   In the supplied runner, scenario brake torque is added after the
%   coordinator.  Therefore brakeRelease is a positive *release amount*;
%   ctrl_coordinator converts it to a negative brake-torque increment before
%   the runner adds it to the scenario command.  This preserves the supplied
%   runner and lets ABS lower an already-applied brake torque.

    MASS_EST = 1500;                 % [kg] nominal vehicle mass for Fx/jerk
    KAPPA_TARGET = 0.12;             % target braking slip magnitude
    KAPPA_ENGAGE = 0.13;             % hysteresis engage threshold
    KAPPA_RELEASE = 0.08;            % hysteresis release threshold
    ABS_GAIN = 5.0e3;                % [Nm/slip] torque-release feedback
    ABS_MAX_RELEASE = 1.8e3;         % [Nm/wheel] bounded ABS authority
    ABS_FILTER_TAU = 0.012;          % [s] suppress 1 ms switching chatter

    if ~isfield(ctrlState, 'intError');       ctrlState.intError = 0; end
    if ~isfield(ctrlState, 'prevForce');      ctrlState.prevForce = 0; end
    if ~isfield(ctrlState, 'wheelSlip');      ctrlState.wheelSlip = zeros(4,1); end
    if ~isfield(ctrlState, 'absActive');      ctrlState.absActive = false(4,1); end
    if ~isfield(ctrlState, 'prevBrakeRelease'); ctrlState.prevBrakeRelease = zeros(4,1); end

    dtSafe = max(dt, 1e-4);
    speedError = vxRef - vx;
    intLimit = min(abs(CTRL.LON.intMax), 20.0);
    intCandidate = local_clip(ctrlState.intError + speedError * dtSafe, ...
                              -intLimit, intLimit);

    accelUnsat = CTRL.LON.Kp * speedError + CTRL.LON.Ki * intCandidate;
    accelCmd = local_clip(accelUnsat, -LIM.MAX_AX, LIM.MAX_AX);
    if abs(accelUnsat) <= LIM.MAX_AX || sign(accelUnsat) ~= sign(speedError)
        ctrlState.intError = intCandidate;
        accelCmd = CTRL.LON.Kp * speedError + CTRL.LON.Ki * ctrlState.intError;
        accelCmd = local_clip(accelCmd, -LIM.MAX_AX, LIM.MAX_AX);
    end

    % Force slew-rate limit implements the requested jerk constraint.
    forceDesired = MASS_EST * accelCmd;
    maxForceStep = MASS_EST * LIM.MAX_JERK * dtSafe;
    forceCmd.Fx_total = local_clip(forceDesired, ...
        ctrlState.prevForce - maxForceStep, ctrlState.prevForce + maxForceStep);
    ctrlState.prevForce = forceCmd.Fx_total;
    forceCmd.brakeRatio = local_clip(-forceCmd.Fx_total / (MASS_EST * LIM.MAX_AX), 0, 1);

    % Per-wheel ABS.  Only negative slip is a brake-lock indication in this
    % model.  Hysteresis keeps control engaged between -0.13 and -0.08.
    wheelSlip = ctrlState.wheelSlip(:);
    if numel(wheelSlip) ~= 4; wheelSlip = zeros(4,1); end
    engage = (ax < -0.2) & (vx > 2.0) & (wheelSlip <= -KAPPA_ENGAGE);
    hold = ctrlState.absActive(:) & (wheelSlip <= -KAPPA_RELEASE);
    ctrlState.absActive = engage | hold;

    slipExcess = max((-wheelSlip) - KAPPA_TARGET, 0);
    desiredRelease = ABS_GAIN * slipExcess;
    desiredRelease(~ctrlState.absActive) = 0;
    desiredRelease = local_clip(desiredRelease, 0, ABS_MAX_RELEASE);

    alpha = dtSafe / (ABS_FILTER_TAU + dtSafe);
    brakeRelease = (1 - alpha) * ctrlState.prevBrakeRelease(:) + ...
                   alpha * desiredRelease;
    brakeRelease = local_clip(brakeRelease, 0, ABS_MAX_RELEASE);
    ctrlState.prevBrakeRelease = brakeRelease;

    % Extra field intentionally carries the 4-wheel ABS correction to the
    % coordinator without modifying the runner's fixed function interface.
    forceCmd.brakeRelease = brakeRelease;
    forceCmd.absActive = ctrlState.absActive;
end

function y = local_clip(x, lowerBound, upperBound)
%LOCAL_CLIP Scalar/vector saturation helper.
    y = min(max(x, lowerBound), upperBound);
end
