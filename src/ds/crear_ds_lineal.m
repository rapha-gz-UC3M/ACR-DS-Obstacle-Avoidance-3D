function model = crear_ds_lineal(att, A)
%CREAR_DS_LINEAL Globally stable linear DS  x_dot = A (x - x*).
%
%   model = crear_ds_lineal(att, A)
%
%   ANALYTICAL stability proof (Lyapunov):
%     V(x) = (x - x*)'(x - x*)  > 0  for x ~= x*
%     V_dot = (x - x*)'(A + A')(x - x*) < 0   if  A + A' < 0  (negative definite)
%   -> x* is globally asymptotically stable.
%
%   Stored in the same format as the LPV-DS (a single component,
%   gamma_1(x) = 1, b_1 = -A x*) so that lpv_ds and everything else is reused.

if nargin < 2
    % symmetric part -I (convergence) + skew-symmetric part (gentle swirl)
    A = -[1.0  0.3  0  ;
         -0.3  1.0  0.2;
          0   -0.2  1.0];
end
assert(all(eig(A + A') < 0), 'A + A'' must be negative definite');

model = struct();
model.ds_gmm = struct('Mu', att(:), 'Sigma', eye(3), 'Priors', 1);
model.A_k = A;
model.b_k = -A * att(:);
model.P   = eye(3);
model.att = att(:);
model.constr_type = 0;               % QLF: A' + A < 0
model.f   = @(x) A * (x - repmat(att(:), 1, size(x,2)));
end
