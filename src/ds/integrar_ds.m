function [X, t] = integrar_ds(ds_fun, x0, dt, T_max, att, tol)
%INTEGRAR_DS Integracion cinematica (Euler) de un DS: x_{k+1} = x_k + dt f(x_k, t_k).
%
%   [X, t] = integrar_ds(ds_fun, x0, dt, T_max, att, tol)
%   ds_fun : @(x,t) -> x_dot   (3x1)
%   Para cuando |x - att| < tol o se alcanza T_max.

N = ceil(T_max/dt) + 1;
X = zeros(3, N);  t = zeros(1, N);
X(:,1) = x0(:);
k = 1;
while k < N
    v = ds_fun(X(:,k), t(k));
    X(:,k+1) = X(:,k) + dt * v;
    t(k+1) = t(k) + dt;
    k = k + 1;
    if norm(X(:,k) - att) < tol, break; end
end
X = X(:,1:k);  t = t(1:k);
end
