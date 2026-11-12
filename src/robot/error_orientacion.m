function e_o = error_orientacion(R_d, R)
%ERROR_ORIENTACION Orientation error as an axis*angle vector (world frame).
%   e_o = theta * k   with  R_d R' = Rot(k, theta)
%   Valid for any angle < pi (it does not have the singularity of using
%   only the skew-symmetric part).
Re = R_d * R';
c  = (trace(Re) - 1) / 2;
c  = min(max(c, -1), 1);
th = acos(c);
v  = 0.5 * [Re(3,2)-Re(2,3); Re(1,3)-Re(3,1); Re(2,1)-Re(1,2)];
if th < 1e-6
    e_o = v;                       % sin(th) ~ th
else
    e_o = th / sin(th) * v;
end
end
