function surf = writing_surface()
%WRITING_SURFACE  First estimate of the drawing base plane (Figure 4), in
%   the robot base frame. To be corrected in Checkpoint 7 (Problem 2a.1)
%   using the 4 measured corner points from the real drawing base.
%
%   This is only an ESTIMATE: no CAD/drawing numeric dimensions for the
%   drawing base were found in the supplied materials, so a physically
%   plausible placement is used (table in front of the robot, pen
%   pointing straight down), sized to comfortably fit the supplied
%   lemniscate path (x in [-0.141,0.141] m, y in [-0.10,0.10] m).
%
%   Fields:
%     origin  (3x1) point on the surface, in base frame (m), that the
%             path's local (x,y)=(0,0) maps to.
%     xdir    (3x1) unit vector: surface's local +x direction, in base frame.
%     ydir    (3x1) unit vector: surface's local +y direction, in base frame.
%     normal  (3x1) unit vector: outward surface normal (away from the
%             table, towards the robot) = xdir x ydir.
%     R       (3x3) rotation [xdir ydir normal], orientation of the pen
%             when touching the surface: tool z-axis = -normal (pointing
%             INTO the table), tool x-axis = xdir.

surf.origin = [0.55; 0.0; -0.10];   % 0.55 m in front of base, 0.10 m below base_link
surf.xdir   = [1; 0; 0];
surf.ydir   = [0; 1; 0];
surf.normal = cross(surf.xdir, surf.ydir);  % = [0;0;1], pointing up
surf.R      = [surf.xdir, surf.ydir, surf.normal];
end
