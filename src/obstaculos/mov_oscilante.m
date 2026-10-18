function cc = mov_oscilante(t, c_medio, amplitud, T, t_cruce)
%MOV_OSCILANTE Trayectoria x_obs(t) de vaiven: c(t) = c_medio + amplitud sin(2 pi (t - t_cruce)/T).
%   Devuelve [c(t), c_dot(t)] (3x2). En t = t_cruce el obstaculo pasa por
%   c_medio (p.ej. justo cuando la pinza llega a ese punto).
w  = 2*pi / T;
fa = w * (t - t_cruce);
cc = [c_medio(:) + amplitud(:) * sin(fa), amplitud(:) * w * cos(fa)];
end
