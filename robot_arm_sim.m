function log = robot_arm_sim(opts)
%ROBOT_ARM_SIM 3D animation of a 7-DOF robot arm (KUKA iiwa-like) doing a
%pick-and-place task along minimum-jerk trajectories.
%
%   Plain MATLAB only - no Robotics System Toolbox needed.
%
%   robot_arm_sim                        % live animation + GIF
%   robot_arm_sim(Live=false)            % render off-screen, just save GIF
%   robot_arm_sim(SaveGif=false)         % live animation only
%   log = robot_arm_sim(...)             % returns time, joint angles, tool path

arguments
    opts.Live    (1,1) logical = true
    opts.SaveGif (1,1) logical = true
    opts.GifFile (1,1) string  = "robot_arm_sim.gif"
end

%% Robot model: standard DH parameters [a alpha d] (KUKA LBR iiwa 14 geometry)
DH = [0 -pi/2 0.360
      0  pi/2 0
      0  pi/2 0.420
      0 -pi/2 0
      0 -pi/2 0.400
      0  pi/2 0
      0  0    0.126];
robot.DH     = DH;
robot.zBase  = 0.06;                                   % pedestal height
robot.tipLen = 0.09;                                   % flange -> grip point
robot.qLim   = deg2rad([170 120 170 120 170 120 175])';
robot.qRest  = deg2rad([0 35 0 -75 0 70 0])';          % preferred posture

Rdown = [1 0 0; 0 -1 0; 0 0 -1];                       % tool pointing down

%% Task: pick the cup and place it somewhere else
cupStart = [0.55; -0.25; 0];
cupEnd   = [0.25;  0.50; 0];
graspH   = 0.07;                                       % grasp height on cup
hover    = 0.35;

home       = [0.45; 0; 0.55];
abovePick  = cupStart + [0;0;hover];
pick       = cupStart + [0;0;graspH];
abovePlace = cupEnd   + [0;0;hover];
place      = cupEnd   + [0;0;graspH];

OPEN = 0.09; CLOSED = 0.062;                           % finger gap [m]
% each row: {target, duration, gripper gap at end, carrying cup?}
plan = {
    abovePick , 2.0, OPEN  , false
    pick      , 1.5, OPEN  , false
    pick      , 0.6, CLOSED, true     % close gripper
    abovePick , 1.5, CLOSED, true
    abovePlace, 2.5, CLOSED, true
    place     , 1.5, CLOSED, true
    place     , 0.6, OPEN  , false    % open gripper
    abovePlace, 1.5, OPEN  , false
    home      , 2.0, OPEN  , false
};

%% Build minimum-jerk reference trajectory
dt = 1/25;
P = home; G = OPEN; C = false;
for i = 1:size(plan,1)
    [pT, T, gT, cT] = plan{i,:};
    t = (dt:dt:T)/T;
    s = 10*t.^3 - 15*t.^4 + 6*t.^5;                    % minimum-jerk profile
    p0 = P(:,end); g0 = G(end);
    P = [P, p0 + (pT - p0).*s];                         %#ok<AGROW>
    G = [G, g0 + (gT - g0).*s];                         %#ok<AGROW>
    C = [C, repmat(cT, 1, numel(t))];                   %#ok<AGROW>
end
N = size(P,2);
time = (0:N-1)*dt;

%% Solve inverse kinematics for every frame
Q = zeros(7,N);
q = ikSolve(robot.qRest, P(:,1), Rdown, robot, 500);
for k = 1:N
    q = ikSolve(q, P(:,k), Rdown, robot, 60);
    Q(:,k) = q;
end

%% Scene
vis = "on"; if ~opts.Live, vis = "off"; end
fig = figure(Color="w", Position=[80 80 1200 620], Visible=vis, ...
             Name="Robot Arm Simulation");
tl = tiledlayout(fig, 1, 2, TileSpacing="compact", Padding="compact");
title(tl, "Animation of Robot Arm Following Minimum Jerk Trajectory", ...
      FontWeight="bold");

ax = gobjects(1,2);
views = [135 22; 70 12];
for j = 1:2
    ax(j) = nexttile(tl);
    hold(ax(j), "on"); axis(ax(j), "equal"); grid(ax(j), "on"); box(ax(j), "on");
    axis(ax(j), [-0.4 0.9 -0.6 0.9 0 1.3]);
    view(ax(j), views(j,:));
    xlabel(ax(j),"X"); ylabel(ax(j),"Y"); zlabel(ax(j),"Z");
    drawFloor(ax(j));
    plot3(ax(j), P(1,:), P(2,:), P(3,:), ":", Color=[0.6 0.6 0.6]); % planned path
    scene(j) = createRobotGraphics(ax(j), cupStart);               %#ok<AGROW>
    camlight(ax(j), "headlight"); lighting(ax(j), "gouraud");
end

%% Animate
cupPos = cupStart;
for k = 1:N
    tic;
    T = fkAll(Q(:,k), robot);
    Ttip = T(:,:,8) * trans([0 0 robot.tipLen]);
    if C(k), cupPos = Ttip(1:3,4) - [0;0;graspH]; end
    for j = 1:2
        updateRobotGraphics(scene(j), T, G(k), cupPos, P(:,1:k));
    end
    drawnow limitrate

    if opts.SaveGif && mod(k-1,2) == 0
        exportgraphics(fig, opts.GifFile, Append=(k>1), Resolution=70);
    end
    if opts.Live, pause(max(0, dt - toc)); end
end
drawnow

%% Joint-angle plot
f2 = figure(Color="w", Visible=vis, Name="Joint Angles");
plot(time, rad2deg(Q'), LineWidth=1.4); grid on
xlabel("Time [s]"); ylabel("Joint angle [deg]");
legend("q"+(1:7), Location="eastoutside");
title("Joint trajectories (solved by damped least-squares IK)");
exportgraphics(f2, "joint_angles.png");
exportgraphics(fig, "robot_arm_final.png");
if ~opts.Live, close([fig f2]); end                    % invisible: nobody else can close them

log = struct("time", time, "q", Q, "toolRef", P, "gripper", G);
end

%% ===================== Kinematics =====================
function T = fkAll(q, robot)
% Returns 4x4x8 stack: base frame and frames 1..7 (flange)
T = zeros(4,4,8);
T(:,:,1) = trans([0 0 robot.zBase]);
for i = 1:7
    a = robot.DH(i,1); al = robot.DH(i,2); d = robot.DH(i,3); th = q(i);
    A = [cos(th) -sin(th)*cos(al)  sin(th)*sin(al) a*cos(th)
         sin(th)  cos(th)*cos(al) -cos(th)*sin(al) a*sin(th)
         0        sin(al)          cos(al)         d
         0        0                0               1];
    T(:,:,i+1) = T(:,:,i) * A;
end
end

function q = ikSolve(q, pd, Rd, robot, maxIter)
% Damped least-squares IK (position + orientation) with null-space
% pull toward a comfortable rest posture.
lambda = 0.02;
for it = 1:maxIter
    T  = fkAll(q, robot);
    Te = T(:,:,8) * trans([0 0 robot.tipLen]);
    p  = Te(1:3,4); R = Te(1:3,1:3);
    eo = 0.5*(cross(R(:,1),Rd(:,1)) + cross(R(:,2),Rd(:,2)) + cross(R(:,3),Rd(:,3)));
    e  = [pd - p; eo];
    if norm(e) < 1e-6, break; end
    J = zeros(6,7);
    for i = 1:7
        z = T(1:3,3,i); o = T(1:3,4,i);
        J(:,i) = [cross(z, p - o); z];
    end
    Jinv = J' / (J*J' + lambda^2*eye(6));
    dq = Jinv*e + (eye(7) - Jinv*J) * 0.05 * (robot.qRest - q);
    q = min(max(q + dq, -robot.qLim), robot.qLim);
end
end

function T = trans(p)
T = [eye(3) p(:); 0 0 0 1];
end

%% ===================== Graphics =====================
function drawFloor(ax)
patch(ax, [-0.4 0.9 0.9 -0.4], [-0.6 -0.6 0.9 0.9], [0 0 0 0], ...
      [0.82 0.82 0.82], EdgeColor="none", FaceLighting="none");
[X,Y,Z] = cylinder([0.13 0.10], 40);                  % pedestal
surf(ax, X, Y, 0.06*Z, FaceColor=[0.25 0.25 0.27], EdgeColor="none");
fill3(ax, 0.10*cos(linspace(0,2*pi,40)), 0.10*sin(linspace(0,2*pi,40)), ...
      0.06*ones(1,40), [0.25 0.25 0.27], EdgeColor="none");
end

function h = createRobotGraphics(ax, cupPos)
orange = [0.93 0.42 0.08];
grey   = [0.30 0.30 0.32];
s = {"FaceColor", orange, "EdgeColor", "none", "SpecularStrength", 0.6, "AmbientStrength", 0.4};
for i = 1:4, h.link(i)  = surf(ax, nan(2), nan(2), nan(2), s{:}); end
for i = 1:4, h.joint(i) = surf(ax, nan(2), nan(2), nan(2), s{:}); end
h.joint(1).FaceColor = grey;                          % base joint
h.flange = surf(ax, nan(2), nan(2), nan(2), FaceColor=grey, EdgeColor="none");
[V,F] = unitBox();
for i = 1:3
    h.grip(i) = patch(ax, Vertices=V, Faces=F, FaceColor=[0.2 0.2 0.2], ...
                      EdgeColor="none");
end
% cup
[cx,cy,cz] = cylinder(0.03, 36);
h.cupLocal = {cx, cy, 0.12*cz};
h.cup = surf(ax, cx+cupPos(1), cy+cupPos(2), 0.12*cz+cupPos(3), ...
             FaceColor=[0.05 0.15 0.8], EdgeColor="none");
h.trail = plot3(ax, nan, nan, nan, "-", Color=[0.55 0.1 0.6], LineWidth=1.5);
h.tip   = plot3(ax, nan, nan, nan, "x", Color=[0.55 0.1 0.6], MarkerSize=10, LineWidth=2);
end

function updateRobotGraphics(h, T, gap, cupPos, path)
O = squeeze(T(1:3,4,:));                              % frame origins
segs  = [1 2; 3 4; 5 6; 7 8];
radii = [0.075 0.065 0.06 0.05];
for i = 1:4
    [X,Y,Z] = cylBetween(O(:,segs(i,1)), O(:,segs(i,2)), radii(i));
    set(h.link(i), XData=X, YData=Y, ZData=Z);
end
jr = [0.085 0.078 0.07 0.06];
jIdx = [1 2 4 6];                                     % base, shoulder, elbow, wrist
for i = 1:4
    [X,Y,Z] = sphereAt(O(:,jIdx(i)) + (i==1)*[0;0;0.02], jr(i));
    set(h.joint(i), XData=X, YData=Y, ZData=Z);
end
Tf = T(:,:,8);
[X,Y,Z] = cylBetween(Tf(1:3,4), Tf(1:3,:)*[0;0;0.02;1], 0.045);
set(h.flange, XData=X, YData=Y, ZData=Z);

% gripper: palm + two fingers (in flange frame, z = approach direction)
set(h.grip(1), Vertices=boxVerts(Tf, [0 0 0.03],  [0.04 0.12 0.025]));
set(h.grip(2), Vertices=boxVerts(Tf, [0  gap/2+0.008 0.085], [0.025 0.014 0.085]));
set(h.grip(3), Vertices=boxVerts(Tf, [0 -gap/2-0.008 0.085], [0.025 0.014 0.085]));

c = h.cupLocal;
set(h.cup, XData=c{1}+cupPos(1), YData=c{2}+cupPos(2), ZData=c{3}+cupPos(3));
set(h.trail, XData=path(1,:), YData=path(2,:), ZData=path(3,:));
set(h.tip, XData=path(1,end), YData=path(2,end), ZData=path(3,end));
end

function [X,Y,Z] = cylBetween(p1, p2, r)
persistent cx cy cz
if isempty(cx), [cx,cy,cz] = cylinder(1, 32); end
v = p2 - p1; L = norm(v);
if L < 1e-9, X = nan(2); Y = X; Z = X; return; end
z = v / L;
t = [1;0;0]; if abs(dot(t,z)) > 0.9, t = [0;1;0]; end
x = cross(t,z); x = x/norm(x); y = cross(z,x);
P = [x y z] * [r*cx(:)'; r*cy(:)'; L*cz(:)'] + p1;
X = reshape(P(1,:), size(cx)); Y = reshape(P(2,:), size(cx)); Z = reshape(P(3,:), size(cx));
end

function [X,Y,Z] = sphereAt(c, r)
persistent sx sy sz
if isempty(sx), [sx,sy,sz] = sphere(24); end
X = c(1) + r*sx; Y = c(2) + r*sy; Z = c(3) + r*sz;
end

function [V,F] = unitBox()
V = [-1 -1 -1; 1 -1 -1; 1 1 -1; -1 1 -1; -1 -1 1; 1 -1 1; 1 1 1; -1 1 1]/2;
F = [1 2 3 4; 5 6 7 8; 1 2 6 5; 2 3 7 6; 3 4 8 7; 4 1 5 8];
end

function V = boxVerts(T, c, d)
[V0,~] = unitBox();
V = (T(1:3,1:3) * (V0.*d + c)' + T(1:3,4))';
end
