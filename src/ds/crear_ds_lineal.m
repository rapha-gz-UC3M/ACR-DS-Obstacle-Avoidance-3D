function model = crear_ds_lineal(att, A)
%CREAR_DS_LINEAL DS lineal globalmente estable  x_dot = A (x - x*).
%
%   model = crear_ds_lineal(att, A)
%
%   Prueba ANALITICA de estabilidad (Lyapunov):
%     V(x) = (x - x*)'(x - x*)  > 0  para x ~= x*
%     V_dot = (x - x*)'(A + A')(x - x*) < 0   si  A + A' < 0  (def. negativa)
%   -> x* es globalmente asintoticamente estable.
%
%   Se guarda con el mismo formato que el LPV-DS (una sola componente,
%   gamma_1(x) = 1, b_1 = -A x*) para reutilizar lpv_ds y todo lo demas.

if nargin < 2
    % parte simetrica -I (convergencia) + parte antisimetrica (giro suave)
    A = -[1.0  0.3  0  ;
         -0.3  1.0  0.2;
          0   -0.2  1.0];
end
assert(all(eig(A + A') < 0), 'A + A'' debe ser definida negativa');

model = struct();
model.ds_gmm = struct('Mu', att(:), 'Sigma', eye(3), 'Priors', 1);
model.A_k = A;
model.b_k = -A * att(:);
model.P   = eye(3);
model.att = att(:);
model.constr_type = 0;               % QLF: A' + A < 0
model.f   = @(x) A * (x - repmat(att(:), 1, size(x,2)));
end
