# robot-control-Matlab
function planar_arm_app
% PLANAR_ARM_APP  Interactive RR planar manipulator: forward & inverse kinematics.
%
%   Run in the MATLAB command window:   >> planar_arm_app
%   Compatible with MATLAB R2014b and newer (classic figure + uicontrol,
%   so it runs on R2020a and older releases as well as on current ones).
%
%   Robot: two revolute joints (q1, q2), two links (L1, L2), base at the origin.
%
%   Forward kinematics (homogeneous transformation chain, base -> TCP):
%       0T1 = Rz(q1) * Tx(L1)
%       0T2 = Rz(q1) * Tx(L1) * Rz(q2) * Tx(L2)
%       TCP position = last column of 0T2,  orientation phi = q1 + q2
%
%   Inverse kinematics (closed form):
%       cos(q2) = (x^2 + y^2 - L1^2 - L2^2) / (2*L1*L2)          (law of cosines)
%       q2      = atan2( +/- sqrt(1 - cos^2 q2), cos q2 )          (two elbow branches)
%       with k1 = L1 + L2*cos q2 and k2 = L2*sin q2 the FK becomes linear in (cos q1, sin q1):
%           x = k1*cos q1 - k2*sin q1,    y = k2*cos q1 + k1*sin q1
%       => cos q1 = (k1*x + k2*y)/(x^2+y^2),  sin q1 = (k1*y - k2*x)/(x^2+y^2)
%       => q1 = atan2(sin q1, cos q1)
%
%   Keyboard (click once on the plot first):
%       Joint mode : Right/Left = q1 +/-,   Up/Down = q2 +/-
%       Task  mode : Right/Left = x_TCP +/-, Up/Down = y_TCP +/-  (IK solved on every key press)
%       Shift = 5x larger step,  M = switch mode,  E = flip elbow,  R = home position

    % ======================== parameters and state ========================
    L         = [1.0 0.8];          % link lengths L1, L2 [m]
    qHome     = deg2rad([30 45]);   % home configuration [rad]
    q         = qHome;              % current joint angles [rad]
    elbowSign = +1;                 % +1 -> q2 >= 0 branch, -1 -> q2 <= 0 branch
    stepQ     = deg2rad(1);         % joint increment per key press [rad]
    stepX     = 0.01;               % Cartesian increment per key press [m]
    tcpPath   = zeros(0, 2);        % recorded TCP positions
    GREEN     = [0.10 0.70 0.20];
    RED       = [0.85 0.10 0.10];
    elbowItems = {'A: q2 >= 0', 'B: q2 <= 0'};

    % ============================ window layout ===========================
    fig = figure('Name', 'RR Planar Manipulator - Kinematics Lab', 'NumberTitle', 'off', ...
                 'MenuBar', 'none', 'ToolBar', 'figure', 'Color', [0.96 0.96 0.97], ...
                 'Units', 'pixels', 'Position', [80 80 1150 650]);
    bg = get(fig, 'Color');

    % ---------- drawing area ----------
    ax = axes('Parent', fig, 'Units', 'normalized', 'Position', [0.06 0.08 0.54 0.86]);
    hold(ax, 'on'); grid(ax, 'on'); axis(ax, 'equal'); box(ax, 'on');
    xlabel(ax, 'x_0 [m]'); ylabel(ax, 'y_0 [m]');
    title(ax, 'RR manipulator in the base frame \{0\}');

    % ---------- mode selector ----------
    modePanel = uipanel('Parent', fig, 'Title', 'Keyboard mode', 'Units', 'normalized', ...
                        'Position', [0.64 0.86 0.34 0.11], 'BackgroundColor', bg);
    modeBtn = uicontrol(modePanel, 'Style', 'togglebutton', 'String', 'Mode: JOINT', ...
                        'Units', 'normalized', 'Position', [0.03 0.15 0.45 0.75], ...
                        'FontWeight', 'bold', 'Callback', @(~, ~) modeChanged());
    pathBox = uicontrol(modePanel, 'Style', 'checkbox', 'String', 'Draw TCP path', ...
                        'Units', 'normalized', 'Position', [0.55 0.15 0.42 0.75], ...
                        'BackgroundColor', bg, 'Value', 0, 'Callback', @(~, ~) clearPath());

    % ---------- tabs ----------
    tabs = uitabgroup('Parent', fig, 'Units', 'normalized', 'Position', [0.64 0.27 0.34 0.58]);
    tJ   = uitab(tabs, 'Title', 'Joint space');
    tT   = uitab(tabs, 'Title', 'Task space');
    tI   = uitab(tabs, 'Title', 'Matrices');

    % ---- Joint space tab ----
    lbl(tJ, 'q1 [deg]', [0.03 0.82 0.20 0.08]);
    sl1 = uicontrol(tJ, 'Style', 'slider', 'Min', -180, 'Max', 180, 'Value', 0, ...
                    'SliderStep', [1 10]/360, 'Units', 'normalized', 'Position', [0.24 0.83 0.50 0.07], ...
                    'Callback', @(s, ~) jointFromUI(1, get(s, 'Value')));
    ed1 = uicontrol(tJ, 'Style', 'edit', 'Units', 'normalized', 'Position', [0.77 0.82 0.20 0.09], ...
                    'Callback', @(s, ~) jointFromEdit(1, s));

    lbl(tJ, 'q2 [deg]', [0.03 0.66 0.20 0.08]);
    sl2 = uicontrol(tJ, 'Style', 'slider', 'Min', -180, 'Max', 180, 'Value', 0, ...
                    'SliderStep', [1 10]/360, 'Units', 'normalized', 'Position', [0.24 0.67 0.50 0.07], ...
                    'Callback', @(s, ~) jointFromUI(2, get(s, 'Value')));
    ed2 = uicontrol(tJ, 'Style', 'edit', 'Units', 'normalized', 'Position', [0.77 0.66 0.20 0.09], ...
                    'Callback', @(s, ~) jointFromEdit(2, s));

    % live update while the slider thumb is dragged
    addlistener(sl1, 'ContinuousValueChange', @(s, ~) jointFromUI(1, get(s, 'Value')));
    addlistener(sl2, 'ContinuousValueChange', @(s, ~) jointFromUI(2, get(s, 'Value')));

    lbl(tJ, 'L1 [m]  (0.1 ... 2)', [0.03 0.44 0.45 0.08]);
    edL1 = uicontrol(tJ, 'Style', 'edit', 'String', sprintf('%.2f', L(1)), ...
                     'Units', 'normalized', 'Position', [0.52 0.44 0.25 0.09], ...
                     'Callback', @(s, ~) lengthFromEdit(1, s));
    lbl(tJ, 'L2 [m]  (0.1 ... 2)', [0.03 0.31 0.45 0.08]);
    edL2 = uicontrol(tJ, 'Style', 'edit', 'String', sprintf('%.2f', L(2)), ...
                     'Units', 'normalized', 'Position', [0.52 0.31 0.25 0.09], ...
                     'Callback', @(s, ~) lengthFromEdit(2, s));
    lbl(tJ, 'Changing a length redraws the workspace ring.', [0.03 0.12 0.94 0.08]);

    % ---- Task space tab ----
    lbl(tT, 'Target x [m]', [0.03 0.82 0.35 0.08]);
    edX = uicontrol(tT, 'Style', 'edit', 'Units', 'normalized', 'Position', [0.42 0.82 0.40 0.09]);
    lbl(tT, 'Target y [m]', [0.03 0.68 0.35 0.08]);
    edY = uicontrol(tT, 'Style', 'edit', 'Units', 'normalized', 'Position', [0.42 0.68 0.40 0.09]);

    lbl(tT, 'Elbow branch', [0.03 0.54 0.35 0.08]);
    elbowDD = uicontrol(tT, 'Style', 'popupmenu', 'String', elbowItems, 'Value', 1, ...
                        'Units', 'normalized', 'Position', [0.42 0.54 0.40 0.09], ...
                        'Callback', @(s, ~) setElbow(1 - 2*(get(s, 'Value') == 2)));

    uicontrol(tT, 'Style', 'pushbutton', 'String', 'Move TCP to target (solve IK)', ...
              'Units', 'normalized', 'Position', [0.03 0.36 0.94 0.11], ...
              'Callback', @(~, ~) moveFromEdit());

    lamp = uicontrol(tT, 'Style', 'text', 'String', '', 'BackgroundColor', GREEN, ...
                     'Units', 'normalized', 'Position', [0.05 0.22 0.07 0.07]);
    lbl(tT, 'last target reachable?', [0.16 0.21 0.80 0.08]);

    % ---- Matrices tab ----
    lbl(tI, 'Homogeneous transformation 0T2 (base -> TCP):', [0.03 0.90 0.94 0.07], 'bold');
    tbl = uitable('Parent', tI, 'Units', 'normalized', 'Position', [0.03 0.56 0.94 0.33], ...
                  'ColumnName', {'col 1', 'col 2', 'col 3', 'col 4'}, 'RowName', [], ...
                  'ColumnWidth', {80, 80, 80, 80}, 'Data', zeros(4));
    info = uicontrol(tI, 'Style', 'edit', 'Max', 2, 'Min', 0, 'Enable', 'inactive', ...
                     'HorizontalAlignment', 'left', 'FontName', 'FixedWidth', ...
                     'Units', 'normalized', 'Position', [0.03 0.03 0.94 0.50]);

    % ---------- buttons + status line ----------
    uicontrol(fig, 'Style', 'pushbutton', 'String', 'Home (R)', 'Units', 'normalized', ...
              'Position', [0.64 0.20 0.165 0.055], 'Callback', @(~, ~) goHome());
    uicontrol(fig, 'Style', 'pushbutton', 'String', 'Flip elbow (E)', 'Units', 'normalized', ...
              'Position', [0.815 0.20 0.165 0.055], 'Callback', @(~, ~) setElbow(-elbowSign));
    statusLbl = uicontrol(fig, 'Style', 'text', 'String', '', 'HorizontalAlignment', 'left', ...
                          'BackgroundColor', [1 1 1], 'Units', 'normalized', ...
                          'Position', [0.64 0.03 0.34 0.15]);

    % ============================ graphic objects =========================
    hWs   = patch(NaN, NaN, [0.86 0.92 1.00], 'Parent', ax, 'EdgeColor', 'none', 'FaceAlpha', 0.6);
    hOut  = plot(ax, NaN, NaN, '--', 'Color', [0.45 0.55 0.80]);
    hIn   = plot(ax, NaN, NaN, '--', 'Color', [0.45 0.55 0.80]);
    hPath = plot(ax, NaN, NaN, ':', 'Color', [0.35 0.35 0.35], 'LineWidth', 1.2);
    plot(ax, 0, 0, 'ks', 'MarkerSize', 16, 'MarkerFaceColor', [0.35 0.35 0.35]);   % base
    hL1   = plot(ax, [0 0], [0 0], '-', 'LineWidth', 9, 'Color', [0.20 0.45 0.70]);
    hL2   = plot(ax, [0 0], [0 0], '-', 'LineWidth', 7, 'Color', [0.92 0.55 0.10]);
    hJ    = plot(ax, [0 0], [0 0], 'o', 'MarkerSize', 10, 'MarkerFaceColor', 'w', ...
                 'MarkerEdgeColor', 'k', 'LineWidth', 1.5);
    hFx   = plot(ax, NaN, NaN, '-', 'Color', RED, 'LineWidth', 2.5);              % x2 axis of TCP frame
    hFy   = plot(ax, NaN, NaN, '-', 'Color', [0.10 0.60 0.20], 'LineWidth', 2.5); % y2 axis of TCP frame
    hGoal = plot(ax, NaN, NaN, 'kx', 'MarkerSize', 14, 'LineWidth', 2);
    hTxt  = text(0, 0, '', 'Parent', ax, 'FontSize', 10, 'VerticalAlignment', 'bottom');

    set(fig, 'WindowKeyPressFcn', @onKey);

    drawWorkspace();
    refresh();
    setStatus(modeHelp());

    % ======================================================================
    %                          nested callbacks
    % ======================================================================

    function refresh()
        % recompute FK and update every view of the robot
        [T01, T02] = fkRR(q, L);
        E = T01(1:2, 4)';                       % elbow position
        P = T02(1:2, 4)';                       % TCP position
        set(hL1, 'XData', [0 E(1)],    'YData', [0 E(2)]);
        set(hL2, 'XData', [E(1) P(1)], 'YData', [E(2) P(2)]);
        set(hJ,  'XData', [0 E(1)],    'YData', [0 E(2)]);

        a  = 0.15 * sum(L);                     % length of the drawn TCP frame axes
        xs = T02(1:2, 1)';  ys = T02(1:2, 2)';  % rotated unit axes = columns of R
        set(hFx, 'XData', [P(1) P(1) + a*xs(1)], 'YData', [P(2) P(2) + a*xs(2)]);
        set(hFy, 'XData', [P(1) P(1) + a*ys(1)], 'YData', [P(2) P(2) + a*ys(2)]);

        phi = atan2(T02(2, 1), T02(1, 1));      % = q1 + q2 (wrapped)
        set(hTxt, 'Position', [P(1) + 0.03, P(2) + 0.03, 0], ...
                  'String', sprintf('TCP (%.3f, %.3f)  \\phi = %.1f deg', P(1), P(2), rad2deg(phi)));

        if get(pathBox, 'Value')
            tcpPath(end + 1, :) = P;
            set(hPath, 'XData', tcpPath(:, 1), 'YData', tcpPath(:, 2));
        end

        if q(2) > 0, elbowSign = +1; elseif q(2) < 0, elbowSign = -1; end
        set(elbowDD, 'Value', ternary(elbowSign > 0, 1, 2));

        qd = rad2deg(q);
        set(sl1, 'Value', min(max(qd(1), -180), 180));  set(ed1, 'String', sprintf('%.1f', qd(1)));
        set(sl2, 'Value', min(max(qd(2), -180), 180));  set(ed2, 'String', sprintf('%.1f', qd(2)));
        set(edX, 'String', sprintf('%.3f', P(1)));       set(edY, 'String', sprintf('%.3f', P(2)));

        set(tbl, 'Data', round(T02 * 1e4) / 1e4);
        detJ = L(1) * L(2) * sin(q(2));
        txt = { sprintf('q1 = %8.2f deg    q2 = %8.2f deg', qd(1), qd(2)), ...
                sprintf('Elbow  E = (%.4f, %.4f) m', E(1), E(2)), ...
                sprintf('TCP    P = (%.4f, %.4f) m', P(1), P(2)), ...
                sprintf('phi = q1 + q2 = %.2f deg', rad2deg(phi)), ...
                sprintf('det J = L1*L2*sin(q2) = %.4f', detJ) };
        if abs(sin(q(2))) < 0.02
            txt{end + 1} = 'WARNING: near singularity (arm stretched or folded)';
        end
        set(info, 'String', txt);
        drawnow limitrate
    end

    function onKey(~, evt)
        % ignore keys while the user is typing in a text field or using a slider/menu
        obj = get(fig, 'CurrentObject');
        if ~isempty(obj) && strcmp(get(obj, 'Type'), 'uicontrol') && ...
                any(strcmp(get(obj, 'Style'), {'edit', 'slider', 'popupmenu'}))
            return
        end
        k = 1;
        if any(strcmp(evt.Modifier, 'shift')), k = 5; end
        switch lower(evt.Key)
            case 'm'
                set(modeBtn, 'Value', ~get(modeBtn, 'Value'));
                modeChanged();  return
            case 'e', setElbow(-elbowSign); return
            case 'r', goHome();             return
            case 'rightarrow', d = [ 1  0];
            case 'leftarrow',  d = [-1  0];
            case 'uparrow',    d = [ 0  1];
            case 'downarrow',  d = [ 0 -1];
            otherwise, return
        end
        if isJoint()
            q = wrapPi(q + k * stepQ * d);       % d(1) -> q1, d(2) -> q2
            refresh();
        else
            moveTo(tcp() + k * stepX * d, false); % d(1) -> x, d(2) -> y
        end
    end

    function ok = moveTo(p, showGoal)
        % move the TCP to p = [x y] using the closed-form IK
        [qNew, ok] = ikRR(p, L, elbowSign);
        if ok
            q = qNew;
            refresh();
            setStatus(sprintf('IK solved: (%.3f, %.3f) m  ->  q1 = %.2f deg, q2 = %.2f deg', ...
                              p(1), p(2), rad2deg(q(1)), rad2deg(q(2))));
            set(lamp, 'BackgroundColor', GREEN);
        else
            setStatus(sprintf(['Target (%.3f, %.3f) m is NOT reachable: the TCP can only reach ' ...
                               '%.2f m <= r <= %.2f m. The robot stays where it is.'], ...
                              p(1), p(2), abs(L(1) - L(2)), L(1) + L(2)));
            set(lamp, 'BackgroundColor', RED);
        end
        if showGoal, set(hGoal, 'XData', p(1), 'YData', p(2)); end
    end

    function moveFromEdit()
        p = [str2double(get(edX, 'String')), str2double(get(edY, 'String'))];
        if any(isnan(p))
            setStatus('Please type numbers for the target x and y.');
            return
        end
        moveTo(p, true);
    end

    function jointFromUI(i, valDeg)
        q(i) = deg2rad(valDeg);
        refresh();
    end

    function jointFromEdit(i, h)
        v = str2double(get(h, 'String'));
        if isnan(v)
            refresh();                            % restore the old value
            setStatus('Please type a number (degrees).');
            return
        end
        jointFromUI(i, min(max(v, -180), 180));
    end

    function lengthFromEdit(i, h)
        v = str2double(get(h, 'String'));
        if isnan(v) || v < 0.1 || v > 2
            set(h, 'String', sprintf('%.2f', L(i)));
            setStatus('Link length must be a number between 0.1 and 2 m.');
            return
        end
        setLength(i, v);
    end

    function setLength(i, val)
        p = tcp();
        L(i) = val;
        set(edL1, 'String', sprintf('%.2f', L(1)));
        set(edL2, 'String', sprintf('%.2f', L(2)));
        drawWorkspace();
        clearPath();
        refresh();
        setStatus(sprintf('L%d set to %.2f m (TCP was at (%.3f, %.3f) m).', i, val, p(1), p(2)));
    end

    function setElbow(s)
        % switch elbow branch while keeping the TCP at the same point
        p = tcp();
        elbowSign = s;
        [qNew, ok] = ikRR(p, L, elbowSign);
        if ok, q = qNew; end
        refresh();
        elbowSign = s;   % keep the request even when q2 = 0 (singular)
        set(elbowDD, 'Value', ternary(s > 0, 1, 2));
        setStatus('Elbow branch changed, TCP position unchanged.');
    end

    function goHome()
        q = qHome;
        clearPath();
        set(hGoal, 'XData', NaN, 'YData', NaN);
        set(lamp, 'BackgroundColor', GREEN);
        refresh();
        setStatus(modeHelp());
    end

    function drawWorkspace()
        t  = linspace(0, 2*pi, 181);
        ro = L(1) + L(2);  ri = abs(L(1) - L(2));
        set(hWs,  'XData', [ro*cos(t) fliplr(ri*cos(t))], 'YData', [ro*sin(t) fliplr(ri*sin(t))]);
        set(hOut, 'XData', ro*cos(t), 'YData', ro*sin(t));
        set(hIn,  'XData', ri*cos(t), 'YData', ri*sin(t));
        lim = 1.15 * ro;
        set(ax, 'XLim', [-lim lim], 'YLim', [-lim lim]);
    end

    function clearPath()
        tcpPath = zeros(0, 2);
        set(hPath, 'XData', NaN, 'YData', NaN);
    end

    function p = tcp()
        [~, T02] = fkRR(q, L);
        p = T02(1:2, 4)';
    end

    function tf = isJoint()
        tf = ~get(modeBtn, 'Value');
    end

    function modeChanged()
        set(modeBtn, 'String', ternary(isJoint(), 'Mode: JOINT', 'Mode: TASK'));
        setStatus(modeHelp());
    end

    function setStatus(msg)
        set(statusLbl, 'String', msg);
    end

    function s = modeHelp()
        if isJoint()
            s = 'JOINT mode: Right/Left change q1, Up/Down change q2 (Shift = 5x). M = Task mode.';
        else
            s = 'TASK mode: Right/Left move x, Up/Down move y of the TCP via IK (Shift = 5x). M = Joint mode.';
        end
    end
end

% ==========================================================================
%                     kinematics (local functions)
% ==========================================================================

function [T01, T02] = fkRR(q, L)
% Forward kinematics by chaining elementary homogeneous transformations.
    T01 = Rz(q(1)) * Tx(L(1));
    T02 = T01 * Rz(q(2)) * Tx(L(2));
end

function [q, ok] = ikRR(p, L, s)
% Closed-form inverse kinematics of the planar RR arm.
%   p = [x y] target in the base frame, L = [L1 L2], s = +1 / -1 elbow branch
    x  = p(1);  y = p(2);
    c2 = (x^2 + y^2 - L(1)^2 - L(2)^2) / (2 * L(1) * L(2));   % law of cosines
    ok = abs(c2) <= 1 + 1e-12;
    q  = [NaN NaN];
    if ~ok, return; end
    c2 = min(max(c2, -1), 1);
    s2 = s * sqrt(1 - c2^2);
    q2 = atan2(s2, c2);

    k1  = L(1) + L(2) * c2;            % component along link 1
    k2  = L(2) * s2;                   % component normal to link 1
    den = k1^2 + k2^2;                 % equals x^2 + y^2
    if den < 1e-12                     % target exactly at the base (only if L1 = L2)
        ok = false;  return
    end
    c1 = (k1 * x + k2 * y) / den;
    s1 = (k1 * y - k2 * x) / den;
    q  = [atan2(s1, c1), q2];
end

function T = Rz(a)
% rotation about z by angle a (4x4 homogeneous)
    T = [cos(a) -sin(a) 0 0;
         sin(a)  cos(a) 0 0;
         0       0      1 0;
         0       0      0 1];
end

function T = Tx(d)
% translation along x by distance d (4x4 homogeneous)
    T = eye(4);
    T(1, 4) = d;
end

function a = wrapPi(a)
% wrap angles into [-pi, pi]
    a = mod(a + pi, 2*pi) - pi;
end

function out = ternary(cond, a, b)
    if cond, out = a; else, out = b; end
end

function h = lbl(parent, str, pos, weight)
% static text label (normalized position inside its parent)
    if nargin < 4, weight = 'normal'; end
    h = uicontrol(parent, 'Style', 'text', 'String', str, 'HorizontalAlignment', 'left', ...
                  'FontWeight', weight, 'Units', 'normalized', 'Position', pos);
end
