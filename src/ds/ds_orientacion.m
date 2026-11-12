function [w, theta] = ds_orientacion(R, R_goal, k_w, w_max)
%DS_ORIENTACION Orientation dynamical system on SO(3) (extension to SE(3)).
%
%   [w, theta] = ds_orientacion(R, R_goal, k_w, w_max)
%
%   w = k_w * log(R_goal R')^v = k_w * theta * k      (desired angular velocity)
%
%   where (k, theta) is the axis-angle of the rotation taking R to R_goal.
%   With R_dot = [w]x R the error angle satisfies  theta_dot = -k_w theta,
%   so V_o = theta^2 is a Lyapunov function:
%       V_o_dot = -2 k_w theta^2 < 0       (stable for theta < pi)
%   and the orientation converges exponentially to R_goal. As in
%   translation, |w| <= w_max is enforced keeping the direction.

e = error_orientacion(R_goal, R);      % theta * k (in the world frame)
theta = norm(e);
w = k_w * e;
nw = norm(w);
if nw > w_max
    w = w * (w_max / nw);
end
end
