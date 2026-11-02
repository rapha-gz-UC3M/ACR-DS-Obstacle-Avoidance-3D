function [X, t] = integrar_ds(ds_fun, x0, dt, T_max, att, tol)
%INTEGRAR_DS Integra un DS con Runge-Kutta de 4o orden (como obs_avoidance_rk4
%   del ejercicio 2), teniendo en cuenta el tiempo para obstaculos moviles.
%
%   [X, t] = integrar_ds(ds_fun, x0, dt, T_max, att, tol)
%   ds_fun : @(x,t) -> x_dot   (3x1)
%   Para cuando |x - att| < tol o se alcanza T_max.

N = ceil(T_max/dt) + 1;
X = zeros(3, N);  t = zeros(1, N);
X(:,1) = x0(:);
k = 1;
while k < N
    x  = X(:,k);  tk = t(k);
    k1 = ds_fun(x, tk);
    k2 = ds_fun(x + dt/2*k1, tk + dt/2);
    k3 = ds_fun(x + dt/2*k2, tk + dt/2);
    k4 = ds_fun(x + dt*k3,   tk + dt);
    X(:,k+1) = x + dt/6 * (k1 + 2*k2 + 2*k3 + k4);
    t(k+1) = tk + dt;
    k = k + 1;
    if norm(X(:,k) - att) < tol, break; end
end
X = X(:,1:k);  t = t(1:k);
end
