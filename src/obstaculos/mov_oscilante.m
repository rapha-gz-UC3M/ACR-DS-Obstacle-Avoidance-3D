function cc = mov_oscilante(t, c_medio, amplitud, T, t_cruce)
%MOV_OSCILANTE Back-and-forth trajectory x_obs(t): c(t) = c_medio + amplitud sin(2 pi (t - t_cruce)/T).
%   Returns [c(t), c_dot(t)] (3x2). At t = t_cruce the obstacle passes through
%   c_medio (e.g. just when the gripper reaches that point).
w  = 2*pi / T;
fa = w * (t - t_cruce);
cc = [c_medio(:) + amplitud(:) * sin(fa), amplitud(:) * w * cos(fa)];
end
