function [dampingCmd, ctrlState] = ctrl_vertical(suspState, ctrlState, CTRL, dt)
%CTRL_VERTICAL Per-wheel hybrid skyhook/groundhook CDC controller.
%
%   Skyhook damping is selected when the damper force can oppose sprung-mass
%   velocity.  When that condition is false, a moderate groundhook component
%   controls wheel-hop without imposing full damping on the vehicle body.

    cMin = CTRL.VER.cMin;
    cMax = CTRL.VER.cMax;
    skyGain = CTRL.VER.skyGain;

    if ~isstruct(suspState) || ~isfield(suspState, 'zs_dot') || ...
            ~isfield(suspState, 'zu_dot')
        dampingCmd = local_clip(1500 * ones(4,1), cMin, cMax);
        return;
    end

    zsDot = suspState.zs_dot(:);
    zuDot = suspState.zu_dot(:);
    if numel(zsDot) ~= 4 || numel(zuDot) ~= 4
        dampingCmd = local_clip(1500 * ones(4,1), cMin, cMax);
        return;
    end

    relVel = zsDot - zuDot;
    skyhookActive = zsDot .* relVel > 0;
    groundhookActive = zuDot .* relVel < 0;

    % Force-form skyhook: c*relVel approximates skyGain*zsDot.  The ratio is
    % bounded by cMin/cMax, so low relative speed cannot create a singularity.
    cSky = skyGain * abs(zsDot) ./ max(abs(relVel), 1e-3);
    cSky = local_clip(cSky, cMin, cMax);

    dampingDesired = cMin * ones(4,1);
    dampingDesired(skyhookActive) = cSky(skyhookActive);
    groundOnly = ~skyhookActive & groundhookActive;
    dampingDesired(groundOnly) = cMin + 0.35 * (cMax - cMin);
    dampingDesired = local_clip(dampingDesired, cMin, cMax);

    % A short first-order filter represents finite CDC valve bandwidth and
    % avoids an unrealistic 1 kHz cMin/cMax toggle.
    if ~isfield(ctrlState, 'prevDamping') || numel(ctrlState.prevDamping) ~= 4
        dampingCmd = dampingDesired;
    else
        alpha = max(dt, 1e-4) / (0.010 + max(dt, 1e-4));
        dampingCmd = (1 - alpha) * ctrlState.prevDamping(:) + alpha * dampingDesired;
    end
    dampingCmd = local_clip(dampingCmd, cMin, cMax);
    ctrlState.prevDamping = dampingCmd;
end

function y = local_clip(x, lowerBound, upperBound)
%LOCAL_CLIP Scalar/vector saturation helper.
    y = min(max(x, lowerBound), upperBound);
end
