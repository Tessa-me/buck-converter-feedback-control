function BuckConverter_LinearSystems

% DC-DC Buck Converter - Feedback Voltage Regulation
% Applied Linear Systems | Virginia Tech

%% System parameters

p.R = 10;
p.L = 1e-3;
p.C = 100e-6;

p.Vin0 = 100;
p.VinAfter = 90;
p.Vref = 50;

p.Ts = 1e-5;
p.Tend = 0.15;
p.tDrop = 0.01;
p.noiseSD = 0.15;

p.names = {'No feedback', 'PI', 'Pole placement', ...
    'Discrete LQR', 'Luenberger + Pole placement', ...
    'Kalman + LQR (LQG)'};

%% State-space model

% States: x = [Inductor current; Capacitor voltage]
% Input: u = duty cycle * Vin

A = [0       -1/p.L;
     1/p.C   -1/(p.R*p.C)];

B = [1/p.L; 0];
C = [0 1];

% Discrete-time model using zero-order hold

plant = c2d(ss(A,B,eye(2),zeros(2,1)),p.Ts,'zoh');

p.Ad = plant.A;
p.Bd = plant.B;
p.Cout = C;

% Augmented model with integral action

Aaug = [p.Ad       zeros(2,1);
        -p.Ts*C    1];

Baug = [p.Bd*p.Vin0; 0];

%% Controller design

% PI controller

p.Kp = 0.016;
p.Ki = 10;

% Pole placement

poles = [-1500 -10000+8000i -10000-8000i];

p.Kpp = place(Aaug,Baug,exp(poles*p.Ts));

% Discrete LQR

Q = diag([1 100 1e7]);
R = 100;

p.Klqr = dlqr(Aaug,Baug,Q,R);

% Luenberger observer

observerPoles = exp([-1800 -2000]*p.Ts);

p.Lobs = place(p.Ad',(C*p.Ad)',observerPoles)';

% Kalman filter

p.Qw = diag([2.5e-9 4e-8]);
p.Rv = p.noiseSD^2;

%% Simulation

t = (0:round(p.Tend/p.Ts))'*p.Ts;

Vin = p.Vin0*ones(size(t));
Vin(t >= p.tDrop) = p.VinAfter;

% Same noise sequence for all controllers

rng(17,'twister');
noise = p.noiseSD*randn(size(t));

% Simulate with and without measurement noise

results = {simulate(p,t,Vin,zeros(size(t))), ...
           simulate(p,t,Vin,noise)};

metrics = {performance(p,results{1}), ...
           performance(p,results{2})};

%% Dashboard

fig = figure('Name','Buck Converter Control Lab', ...
    'NumberTitle','off', ...
    'Visible','on', ...
    'WindowStyle','normal', ...
    'Position',[70 70 1250 760]);

isDark = false;
shown = true(numel(p.names),1);

addText('BUCK CONVERTER CONTROL LAB', ...
    [.03 .94 .70 .04],17,'bold');

addText('Click legend entries to show or hide controllers.', ...
    [.03 .86 .28 .05],10,'normal');

addText(sprintf('INPUT DISTURBANCE\n100 V to 90 V at 10 ms'), ...
    [.03 .75 .27 .08],11,'bold');

noiseCheck = uicontrol(fig, ...
    'Style','checkbox', ...
    'Units','normalized', ...
    'Position',[.03 .69 .27 .045], ...
    'String','Enable sensor noise (SD = 0.15 V)', ...
    'Value',0, ...
    'Callback',@refresh);

addText(sprintf(['Reference voltage: 50 V\n' ...
    'Sample time: 10 us\n' ...
    'R: 10 ohm | L: 1 mH | C: 100 uF']), ...
    [.03 .59 .28 .09],10,'normal');

resetButton = uicontrol(fig, ...
    'Style','pushbutton', ...
    'Units','normalized', ...
    'Position',[.03 .52 .26 .045], ...
    'String','Reset to defaults', ...
    'Callback',@reset);

themeButton = uicontrol(fig, ...
    'Style','pushbutton', ...
    'Units','normalized', ...
    'Position',[.79 .93 .18 .045], ...
    'Callback',@toggleTheme);

addText(sprintf(['PI uses measured voltage.\n' ...
    'Pole placement and LQR use actual states.\n' ...
    'Observers estimate the internal states.\n' ...
    'All controllers adjust the duty cycle.']), ...
    [.03 .36 .28 .13],10,'normal');

metricTable = uitable(fig, ...
    'Units','normalized', ...
    'Position',[.03 .07 .28 .26], ...
    'ColumnName',{'Controller','Final error (V)','IAE (V*s)'}, ...
    'ColumnWidth',{175,85,65}, ...
    'RowName',[]);

%% Plotting

ax = gobjects(1,3);
curves = gobjects(numel(p.names),3);
refs = gobjects(1,4);

plotTitles = {'Output voltage', ...
              'Inductor current', ...
              'Duty cycle'};

units = {'Voltage (V)', ...
         'Current (A)', ...
         'Duty (0 to 1)'};

fields = {'v','i','d'};

colors = lines(numel(p.names));

for q = 1:3

    ax(q) = axes('Parent',fig, ...
        'Position',[.35 .69-.27*(q-1) .46 .20]);

    hold(ax(q),'on');
    grid(ax(q),'on');

    values = results{1}.(fields{q});

    for j = 1:numel(p.names)

        curves(j,q) = plot(ax(q),t,values(:,j), ...
            'Color',colors(j,:), ...
            'LineWidth',1.4, ...
            'DisplayName',p.names{j});

    end

    refs(q) = xline(ax(q),p.tDrop,':', ...
        'HandleVisibility','off');

    title(ax(q),plotTitles{q});
    ylabel(ax(q),units{q});
    xlim(ax(q),[0 p.Tend]);

end

refs(4) = yline(ax(1),p.Vref,'--','50 V reference', ...
    'HandleVisibility','off');

xlabel(ax(3),'Time (s)');

lgd = legend(ax(1),curves(:,1),p.names, ...
    'AutoUpdate','off','FontSize',8);

lgd.Units = 'normalized';
lgd.Position = [.815 .69 .18 .20];
lgd.ItemHitFcn = @toggleController;

applyTheme();
refresh();

figure(fig);
drawnow;

%% Dashboard functions

    function addText(str,pos,sz,weight)

        uicontrol(fig, ...
            'Style','text', ...
            'String',str, ...
            'Units','normalized', ...
            'Position',pos, ...
            'FontSize',sz, ...
            'FontWeight',weight, ...
            'HorizontalAlignment','left');

    end

    function refresh(varargin)

        idx = 1 + noiseCheck.Value;

        for a = 1:3

            values = results{idx}.(fields{a});

            for c = 1:numel(p.names)

                curves(c,a).YData = values(:,c);

                if shown(c)
                    curves(c,a).Visible = 'on';
                else
                    curves(c,a).Visible = 'off';
                end

            end

            ylim(ax(a),'auto');

        end

        metricTable.Data = table2cell(metrics{idx}(shown, ...
            {'Controller','FinalAbsError_V','IAE_Vs'}));

    end

    function toggleController(~,event)

        j = find(curves(:,1) == event.Peer,1);

        if ~isempty(j)
            shown(j) = ~shown(j);
            refresh();
        end

    end

    function reset(~,~)

        shown(:) = true;
        noiseCheck.Value = 0;
        refresh();

    end

    function toggleTheme(~,~)

        isDark = ~isDark;
        applyTheme();

    end

    function applyTheme()

        if isDark

            bg = [.12 .13 .15];
            fg = [.92 .93 .95];
            plotBg = [.08 .09 .11];
            buttonBg = [.25 .27 .31];
            tableBg = [.16 .17 .20; .20 .21 .24];

            themeButton.String = 'Switch to light mode';

        else

            bg = [.94 .94 .94];
            fg = [0 0 0];
            plotBg = [1 1 1];
            buttonBg = [.96 .96 .96];
            tableBg = [1 1 1; .96 .96 .96];

            themeButton.String = 'Switch to dark mode';

        end

        fig.Color = bg;

        set(findall(fig,'Type','uicontrol'), ...
            'BackgroundColor',bg, ...
            'ForegroundColor',fg);

        set([themeButton resetButton], ...
            'BackgroundColor',buttonBg);

        set(metricTable, ...
            'BackgroundColor',tableBg, ...
            'ForegroundColor',fg);

        set(ax,'Color',plotBg, ...
            'XColor',fg, ...
            'YColor',fg, ...
            'GridColor',fg, ...
            'GridAlpha',.15);

        for a = 1:3

            set([ax(a).Title ax(a).XLabel ax(a).YLabel], ...
                'Color',fg);

        end

        set(refs,'Color',fg);

        set(lgd,'Color',bg, ...
            'TextColor',fg, ...
            'EdgeColor',fg);

    end

end

%% Converter simulation

function r = simulate(p,t,Vin,noise)

n = numel(p.names);
N = numel(t);

r.t = t;
r.v = zeros(N,n);
r.i = zeros(N,n);
r.d = zeros(N,n);

% Nominal operating point

x0 = [p.Vref/p.R; p.Vref];
d0 = p.Vref/p.Vin0;

I = eye(2);
C = p.Cout;

for j = 1:n

    x = x0;

    % Initial observer estimation error

    xhat = x0 + [.3; -.5];

    P = eye(2);
    z = 0;

    for k = 1:N

        y = C*x + noise(k);
        e = p.Vref - y;

        %% Control law

        switch j

            case 1  % Open loop

                d = d0;

            case 2  % PI controller

                d = d0 + p.Kp*e + p.Ki*z;

            case 3  % Pole placement

                d = d0 - p.Kpp*[x-x0; z];

            case 4  % Discrete LQR

                d = d0 - p.Klqr*[x-x0; z];

            case 5  % Luenberger + Pole placement

                d = d0 - p.Kpp*[xhat-x0; z];

            case 6  % Kalman + LQR (LQG)

                d = d0 - p.Klqr*[xhat-x0; z];

        end

        % Limit duty cycle between 0 and 1

        d = max(0,min(1,d));

        % Store simulation results

        r.i(k,j) = x(1);
        r.v(k,j) = x(2);
        r.d(k,j) = d;

        if k == N
            break;
        end

        %% Integral action and anti-windup

        if j > 1

            saturatedHigh = (d >= 1-1e-12 && e > 0);
            saturatedLow = (d <= 1e-12 && e < 0);

            if ~(saturatedHigh || saturatedLow)
                z = z + p.Ts*e;
            end

        end

        %% Plant update

        u = d*Vin(k);

        x = p.Ad*x + p.Bd*u;

        %% State estimation

        if j >= 5

            % State prediction

            xhat = p.Ad*xhat + p.Bd*u;

            yNext = C*x + noise(k+1);

            if j == 5

                % Fixed Luenberger observer gain

                gain = p.Lobs;

            else

                % Kalman covariance prediction

                Pminus = p.Ad*P*p.Ad' + p.Qw;

                % Kalman gain

                gain = Pminus*C'/(C*Pminus*C' + p.Rv);

                % Covariance correction

                M = I-gain*C;

                P = M*Pminus*M' + gain*p.Rv*gain';

            end

            % State correction using measured voltage

            xhat = xhat + gain*(yNext-C*xhat);

        end

    end

end

end

%% Performance evaluation

function T = performance(p,r)

% Evaluate performance after the input disturbance

post = r.t >= p.tDrop;

t = r.t(post);
v = r.v(post,:);
d = r.d(post,:);

e = abs(p.Vref-v);

finalError = e(end,:)';
IAE = trapz(t,e,1)';
peakError = max(e,[],1)';

% Settling time within +/- 2% of reference voltage

settlingTime = nan(numel(p.names),1);

for j = 1:numel(p.names)

    last = find(e(:,j) > 0.02*p.Vref,1,'last');

    if isempty(last)

        settlingTime(j) = 0;

    elseif last < numel(t)

        settlingTime(j) = 1000*(t(last+1)-p.tDrop);

    end

end

T = table(p.names(:), ...
    v(end,:)', ...
    finalError, ...
    IAE, ...
    peakError, ...
    min(v,[],1)', ...
    max(v,[],1)', ...
    settlingTime, ...
    d(end,:)', ...
    min(d,[],1)', ...
    max(d,[],1)', ...
    'VariableNames',{'Controller', ...
    'FinalVoltage_V', ...
    'FinalAbsError_V', ...
    'IAE_Vs', ...
    'PeakAbsError_V', ...
    'MinVoltage_V', ...
    'MaxVoltage_V', ...
    'Settling_ms', ...
    'FinalDuty', ...
    'MinDuty', ...
    'MaxDuty'});

end