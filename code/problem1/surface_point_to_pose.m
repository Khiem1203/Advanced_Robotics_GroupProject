function T = surface_point_to_pose(surf, x, y)
%SURFACE_POINT_TO_POSE  4x4 target pose in base frame for a path point
%   (x,y) expressed in the local 2D frame of the writing surface, with the
%   pen held normal to the surface (tool z-axis pointing into the table).
%
%   surf is the struct returned by writing_surface().

p = surf.origin + x*surf.xdir + y*surf.ydir;

zdir = -surf.normal;                 % pen points INTO the table
ydir2 = cross(zdir, surf.xdir);
ydir2 = ydir2 / norm(ydir2);
R = [surf.xdir, ydir2, zdir];

T = eye(4);
T(1:3,1:3) = R;
T(1:3,4) = p;
end
