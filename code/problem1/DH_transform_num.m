function T = DH_transform_num(a, alpha, d, theta)
%DH_TRANSFORM_NUM  Modified (Craig) DH link transform, numeric, radians.
% Same convention/matrix layout as DH_transform.m from the Mirobot
% example, but numeric (no symbolic toolbox) and angles in radians.
%
%   T_i^{i-1} = Rotx(alpha) * Transx(a) * Rotz(theta) * Transz(d)

ca = cos(alpha); sa = sin(alpha);
ct = cos(theta); st = sin(theta);

T = [ ct           -st            0        a      ;
      st*ca         ct*ca        -sa      -sa*d    ;
      st*sa         ct*sa         ca       ca*d    ;
      0             0             0        1      ];
end
