function [estimated_pose] = estimate_pose(read_only_vars, public_vars)
%ESTIMATE_POSE Summary of this function goes here
%{
if isfield(public_vars, 'mu') && any(~isnan(public_vars.mu))
    estimated_pose = public_vars.mu;
else
    if read_only_vars.counter > 101
        x = mean(public_vars.particles(:,1));
        y = mean(public_vars.particles(:,2));
        estimated_pose = [x,y,0];
    else
        estimated_pose = [nan,nan,0];
    end
end
%}

if isfield(public_vars, 'particles') && ~isempty(public_vars.particles)
    p = public_vars.particles;
    x     = mean(p(:, 1));
    y     = mean(p(:, 2));
    theta = atan2(mean(sin(p(:, 3))), mean(cos(p(:, 3))));
    estimated_pose = [x, y, theta];
elseif isfield(public_vars, 'mu')
    estimated_pose = public_vars.mu';
else
    estimated_pose = [nan, nan, nan];
end

end

