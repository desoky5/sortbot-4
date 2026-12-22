%% SortBot-4 arm: forward kinematics and workspace
% Peter Corke's Robotics Toolbox for MATLAB (RVC, release 10.4).
%
% Builds a standard-DH SerialLink model of the arm (base yaw + shoulder, elbow
% and wrist pitch), prints where the gripper is for every pose taught in
% sortbot_arm.ino, and saves figures to kinematics/figures/:
%   arm_3d.png        toolbox plot of the arm at the pick pose
%   taught_poses.png  side view of the arm at HOME, PICK and the three drop poses
%   workspace.png     reachable grasp points, side and top view
%
% Run from MATLAB:   run('~/sortbot/kinematics/arm_fk.m')
%
% Measured link lengths (centre of one joint axis to the next):
%   base table -> shoulder axis height  112 mm
%   shoulder axis offset (forward)       10 mm (estimate)
%   shoulder -> elbow                   201 mm
%   elbow -> wrist                      140 mm
%   wrist -> grasp point                 76 mm
%
% Servo angle -> joint angle (servo degrees, as in the sketch):
%   base      90 = facing the pick spot;           q1 = b - 90
%   shoulder  90 = upper arm vertical;              q2 = 180 - s  (elevation)
%   elbow      0 = forearm in line with upper arm;  q3 = -e       (bends down)
%   wrist     90 = hand in line with forearm;       q4 = -(w - 90)
% The shoulder rule is written in the sketch; the elbow and wrist rules are
% inferred from the taught poses (HOME {90,90,90} has the forearm horizontal,
% and the red/green/blue drop poses land in the right near -> far order).

clear; close all; clc;

here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
outdir = fullfile(here, 'figures');
if ~exist(outdir, 'dir'), mkdir(outdir); end

if ~exist('SerialLink', 'class')
    run(fullfile(getenv('HOME'), 'rvctools', 'common', 'startup_rvc.m'));
end

%% Geometry (m) and limits
H_SHOULDER = 0.112;  OFFSET = 0.010;
L_UPPER = 0.201;     L_FORE = 0.140;   L_HAND = 0.076;

% Software limits from sortbot_arm.ino (servo deg): base, shoulder, elbow, wrist
SERVO_MIN = [20  80   0   0];
SERVO_MAX = [160 165 180 180];

servo2q = @(b, s, e, w) deg2rad([b - 90, 180 - s, -e, -(w - 90)]);

qa = servo2q(SERVO_MIN(1), SERVO_MIN(2), SERVO_MIN(3), SERVO_MIN(4));
qb = servo2q(SERVO_MAX(1), SERVO_MAX(2), SERVO_MAX(3), SERVO_MAX(4));
qlim = sort([qa; qb])';     % 4 x 2, [min max] per joint

%% DH model
L(1) = Link('d', H_SHOULDER, 'a', OFFSET, 'alpha', pi/2, 'qlim', qlim(1,:));
L(2) = Link('d', 0, 'a', L_UPPER, 'alpha', 0, 'qlim', qlim(2,:));
L(3) = Link('d', 0, 'a', L_FORE,  'alpha', 0, 'qlim', qlim(3,:));
L(4) = Link('d', 0, 'a', L_HAND,  'alpha', 0, 'qlim', qlim(4,:));
arm = SerialLink(L, 'name', 'SortBot-4');
disp(arm);

%% Taught poses {shoulder, elbow, wrist}, base at 90
names  = {'HOME', 'PICK\_ABOVE', 'PICK\_AT', 'DROP red', 'DROP green', 'DROP blue'};
poses  = [ 90  90 90;
          125  90 90;
          140  90 90;
          120 100 90;
          140  70 90;
          155  50 90];
colours = [0.45 0.45 0.45; 0.70 0.70 0.70; 0 0 0;
           0.84 0.15 0.16; 0.17 0.63 0.17; 0.12 0.47 0.71];

fprintf('\n%-12s %-12s %12s %13s %10s\n', 'pose', 'servo s,e,w', 'reach x (cm)', 'height z (cm)', 'hand pitch');
for k = 1:size(poses, 1)
    p = poses(k, :);
    T = arm.fkine(servo2q(90, p(1), p(2), p(3)));
    t = T.t;
    pitch = (180 - p(1)) - p(2) - (p(3) - 90);   % degrees from horizontal
    fprintf('%-12s %-12s %12.1f %13.1f %9d deg\n', strrep(names{k}, '\', ''), ...
        sprintf('%d,%d,%d', p), 100*t(1), 100*t(3), pitch);
end

%% Figure 1: toolbox 3-D plot at the pick pose
f1 = figure('Color', 'w', 'Position', [100 100 700 600]);
theme(f1, 'light');   % R2025 follows the desktop dark theme otherwise
qpick = servo2q(90, 140, 90, 90);
arm.plot(qpick, 'workspace', [-0.15 0.45 -0.3 0.3 0 0.45], ...
         'noname', 'jointdiam', 1.5, 'nowrist', 'view', [35 25]);
title('SortBot-4 at PICK\_AT \{140, 90, 90\} (Robotics Toolbox for MATLAB)');
exportgraphics(f1, fullfile(outdir, 'arm_3d.png'), 'Resolution', 200);

%% Figure 2: taught poses, side view
f2 = figure('Color', 'w', 'Position', [100 100 800 600]);
theme(f2, 'light');
hold on; grid on; box on;
fill([-15 50 50 -15], [-3 -3 0 0], [0.85 0.85 0.85], 'EdgeColor', 'none', ...
     'HandleVisibility', 'off');
h = gobjects(size(poses, 1), 1);
for k = 1:size(poses, 1)
    p = poses(k, :);
    pts = jointPoints(arm, servo2q(90, p(1), p(2), p(3)), H_SHOULDER);
    h(k) = plot(100*pts(:,1), 100*pts(:,3), '-o', 'Color', colours(k,:), ...
        'LineWidth', 2.2, 'MarkerSize', 4, 'MarkerFaceColor', colours(k,:), ...
        'DisplayName', sprintf('%s \\{%d, %d, %d\\}', names{k}, p));
    plot(100*pts(end,1), 100*pts(end,3), 'p', 'MarkerSize', 16, ...
        'MarkerFaceColor', colours(k,:), 'MarkerEdgeColor', 'w', 'HandleVisibility', 'off');
end
yline(0, 'Color', [0.3 0.3 0.3], 'HandleVisibility', 'off');
axis equal; xlim([-12 48]); ylim([-3 46]);
xlabel('reach x (cm)'); ylabel('height z above table (cm)');
title('Taught poses, side view (base at 90\circ), star = grasp point');
legend(h, 'Location', 'northeast', 'FontSize', 9);
exportgraphics(f2, fullfile(outdir, 'taught_poses.png'), 'Resolution', 200);

%% Figure 3: workspace (Monte Carlo over the software joint limits)
rng(1);
N = 30000;
S = SERVO_MIN + rand(N, 4) .* (SERVO_MAX - SERVO_MIN);
Q = deg2rad([S(:,1) - 90, 180 - S(:,2), -S(:,3), -(S(:,4) - 90)]);
tips   = zeros(N, 3);
wrists = zeros(N, 3);
for i = 1:N
    [~, Tall] = arm.fkine(Q(i,:));       % frames after each joint
    tips(i,:)   = Tall(4).t';
    wrists(i,:) = Tall(3).t';
end
ok = tips(:,3) >= 0 & wrists(:,3) >= 0;  % grasp point and wrist above the table
tips = tips(ok, :);
r = hypot(tips(:,1), tips(:,2));
fprintf('\nworkspace: %d of %d samples above the table, max reach %.1f cm, max height %.1f cm\n', ...
    nnz(ok), N, 100*max(r), 100*max(tips(:,3)));

f3 = figure('Color', 'w', 'Position', [100 100 1300 560]);
theme(f3, 'light');
blue = [0.12 0.47 0.71];

subplot(1, 2, 1); hold on; grid on; box on;
scatter(100*r, 100*tips(:,3), 4, blue, 'filled', 'MarkerFaceAlpha', 0.35, ...
    'HandleVisibility', 'off');
for k = 1:size(poses, 1)
    p = poses(k, :);
    t = arm.fkine(servo2q(90, p(1), p(2), p(3))).t;
    plot(100*t(1), 100*t(3), 'p', 'MarkerSize', 16, 'MarkerFaceColor', colours(k,:), ...
        'MarkerEdgeColor', 'w', 'DisplayName', names{k});
end
yline(0, 'Color', [0.3 0.3 0.3], 'HandleVisibility', 'off');
axis equal; xlabel('radial reach r (cm)'); ylabel('height z above table (cm)');
title('Side view: reachable grasp points');
legend('Location', 'northeast', 'FontSize', 9);

subplot(1, 2, 2); hold on; grid on; box on;
scatter(100*tips(:,1), 100*tips(:,2), 4, blue, 'filled', 'MarkerFaceAlpha', 0.25, ...
    'HandleVisibility', 'off');
plot(0, 0, 'ks', 'MarkerSize', 9, 'MarkerFaceColor', 'k', 'DisplayName', 'base');
for k = 1:size(poses, 1)
    p = poses(k, :);
    t = arm.fkine(servo2q(90, p(1), p(2), p(3))).t;
    plot(100*t(1), 100*t(2), 'p', 'MarkerSize', 16, 'MarkerFaceColor', colours(k,:), ...
        'MarkerEdgeColor', 'w', 'HandleVisibility', 'off');
end
axis equal; xlabel('x, forward (cm)'); ylabel('y, left (cm)');
title(sprintf('Top view: base %d-%d\\circ (now fixed at 90\\circ)', SERVO_MIN(1), SERVO_MAX(1)));
legend('Location', 'southwest', 'FontSize', 9);

sgtitle('SortBot-4 workspace (software joint limits, grasp point and wrist above the table)');
exportgraphics(f3, fullfile(outdir, 'workspace.png'), 'Resolution', 200);

fprintf('figures saved in %s\n', outdir);

%% helper
function pts = jointPoints(arm, q, h)
    % base, shoulder, elbow, wrist, grasp point (5 x 3)
    [~, Tall] = arm.fkine(q);
    pts = [0 0 0; 0 0 h];
    for j = 1:numel(Tall)
        pts(end+1, :) = Tall(j).t'; %#ok<AGROW>
    end
end
