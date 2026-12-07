%% run_problem1.m
% 문제 1 시뮬레이션 실행 + 보고서용 그래프 저장
%  시나리오 1~3: 고도 / 속도 / 방위 단독 계단응답 (각 60 s)
%  시나리오 4  : 복합 (5 s 고도 +50 m, 40 s 속도 +5 m/s, 70 s 방위 +90 deg)
% 그래프는 '결과' 폴더에 PNG 로 저장 (파일 이름: 문제1_시나리오_번호_내용.png)

clear; clc; close all;
mdl = 'problem1_main';
load_system(mdl);
outdir = '결과';
if ~exist(outdir, 'dir'), mkdir(outdir); end

scn = struct( ...
  'name', {'S1_고도 상승', 'S2_속도 증가', 'S3_방위 선회', 'S4_복합 명령'}, ...
  'title',{'고도 +50 m 계단응답', '속도 +5 m/s 계단응답', '방위 +30 deg 계단응답', '복합 명령'}, ...
  'dh',   {50, 0, 0, 50}, ...
  'dV',   {0, 5, 0, 5}, ...
  'dpsi', {0, 0, deg2rad(30), deg2rad(90)}, ...
  't_h',  {5, 1e3, 1e3, 5}, ...
  't_V',  {1e3, 5, 1e3, 40}, ...
  't_psi',{1e3, 1e3, 5, 70}, ...
  'T',    {60, 60, 60, 120});

for k = 1:numel(scn)
    s = scn(k);
    init_problem1;                                   % 게인/트림 로드
    dh = s.dh; dV = s.dV; dpsi = s.dpsi;             % 시나리오 명령 덮어쓰기
    t_h = s.t_h; t_V = s.t_V; t_psi = s.t_psi;
    keep_cmd = true;                                 % 모델 InitFcn 이 시나리오를 덮어쓰지 않도록
    out = sim(mdl, 'StopTime', num2str(s.T));
    R = parseOut(out);
    plotAll(R, s, outdir);
    printMetrics(R, s);
end

keep_cmd = false;                                    % 이후 수동 Run 은 기본 명령 사용

%% ================= 함수 =================
function R = parseOut(out)
    t = out.tout;  y = out.yout;
    % Out1 dwdt(1:3) Out2 Abb(4:6) Out3 Xe(7:9) Out4 eul(10:12)
    % Out5 Vb(13:15) Out6 wb(16:18) Out7 log_cmd(19:29)
    R.t   = t;
    R.N   = y(:,7);  R.E = y(:,8);  R.h = -y(:,9);
    R.phi = y(:,10); R.th = y(:,11); R.psi = y(:,12);
    R.V   = vecnorm(y(:,13:15), 2, 2);
    R.p   = y(:,16); R.q = y(:,17); R.r = y(:,18);
    c = y(:,19:29);
    R.hc = c(:,1); R.Vc = c(:,2); R.psic = c(:,3);
    R.phic = c(:,4); R.thc = c(:,5);
    R.pc = c(:,6); R.qc = c(:,7);
    R.da = c(:,8); R.de = c(:,9); R.dr = c(:,10); R.thr = c(:,11);
end

function plotAll(R, s, outdir)
    d = @rad2deg;
    % --- Autopilot 응답
    f1 = figure('Name', [s.name ' Autopilot'], 'Position', [50 50 900 700]);
    subplot(3,1,1); plot(R.t, R.hc, 'r--', R.t, R.h, 'b', 'LineWidth', 1.2); grid on;
    ylabel('h [m]'); legend('h_{cmd}', 'h', 'Location', 'best'); title([s.title ' - Autopilot']);
    subplot(3,1,2); plot(R.t, R.Vc, 'r--', R.t, R.V, 'b', 'LineWidth', 1.2); grid on;
    ylabel('V_T [m/s]'); legend('V_{T,cmd}', 'V_T', 'Location', 'best');
    subplot(3,1,3); plot(R.t, d(R.psic), 'r--', R.t, d(R.psi), 'b', 'LineWidth', 1.2); grid on;
    ylabel('\psi [deg]'); xlabel('t [s]'); legend('\psi_{cmd}', '\psi', 'Location', 'best');
    exportgraphics(f1, fullfile(outdir, ['문제1_' s.name '_1_오토파일럿 응답.png']), 'Resolution', 200);

    % --- CAS 응답
    f2 = figure('Name', [s.name ' CAS'], 'Position', [100 50 900 500]);
    subplot(2,1,1); plot(R.t, d(R.phic), 'r--', R.t, d(R.phi), 'b', 'LineWidth', 1.2); grid on;
    ylabel('\phi [deg]'); legend('\phi_{cmd}', '\phi', 'Location', 'best'); title([s.title ' - CAS']);
    subplot(2,1,2); plot(R.t, d(R.thc), 'r--', R.t, d(R.th), 'b', 'LineWidth', 1.2); grid on;
    ylabel('\theta [deg]'); xlabel('t [s]'); legend('\theta_{cmd}', '\theta', 'Location', 'best');
    exportgraphics(f2, fullfile(outdir, ['문제1_' s.name '_2_CAS 자세 응답.png']), 'Resolution', 200);

    % --- SAS 응답
    f3 = figure('Name', [s.name ' SAS'], 'Position', [150 50 900 700]);
    subplot(3,1,1); plot(R.t, d(R.pc), 'r--', R.t, d(R.p), 'b', 'LineWidth', 1.2); grid on;
    ylabel('p [deg/s]'); legend('p_{cmd}', 'p', 'Location', 'best'); title([s.title ' - SAS']);
    subplot(3,1,2); plot(R.t, d(R.qc), 'r--', R.t, d(R.q), 'b', 'LineWidth', 1.2); grid on;
    ylabel('q [deg/s]'); legend('q_{cmd}', 'q', 'Location', 'best');
    subplot(3,1,3); plot(R.t, 0*R.t, 'r--', R.t, d(R.r), 'b', 'LineWidth', 1.2); grid on;
    ylabel('r [deg/s]'); xlabel('t [s]'); legend('r_{cmd}=0', 'r', 'Location', 'best');
    exportgraphics(f3, fullfile(outdir, ['문제1_' s.name '_3_SAS 각속도 응답.png']), 'Resolution', 200);

    % --- 조종 입력
    f4 = figure('Name', [s.name ' Controls'], 'Position', [200 50 900 500]);
    subplot(2,1,1); plot(R.t, d([R.da R.de R.dr]), 'LineWidth', 1.2); grid on;
    ylabel('[deg]'); legend('aileron', 'elevator', 'rudder', 'Location', 'best');
    title([s.title ' - 조종 입력']);
    subplot(2,1,2); plot(R.t, R.thr, 'k', 'LineWidth', 1.2); grid on;
    ylabel('Throttle'); xlabel('t [s]'); ylim([0 1.05]);
    exportgraphics(f4, fullfile(outdir, ['문제1_' s.name '_4_조종 입력.png']), 'Resolution', 200);

    % --- 수평 궤적 (방위 시나리오)
    if s.dpsi ~= 0
        f5 = figure('Name', [s.name ' Trajectory'], 'Position', [250 50 600 600]);
        plot(R.E, R.N, 'b', 'LineWidth', 1.2); grid on; axis equal;
        xlabel('E [m]'); ylabel('N [m]'); title([s.title ' - 수평 궤적']);
        exportgraphics(f5, fullfile(outdir, ['문제1_' s.name '_5_수평 궤적.png']), 'Resolution', 200);
    end
end

function printMetrics(R, s)
    fprintf('\n===== %s =====\n', s.title);
    stepInfo('h  [m]  ', R.t, R.h,          R.hc(1),          R.hc(end),          s.t_h);
    stepInfo('V  [m/s]', R.t, R.V,          R.Vc(1),          R.Vc(end),          s.t_V);
    stepInfo('psi[deg]', R.t, rad2deg(R.psi), rad2deg(R.psic(1)), rad2deg(R.psic(end)), s.t_psi);
    fprintf('  최대 |phi| = %.1f deg, theta 범위 = %.1f ~ %.1f deg\n', ...
        max(abs(rad2deg(R.phi))), min(rad2deg(R.th)), max(rad2deg(R.th)));
    fprintf('  조종면 최대: ail %.1f, ele %.1f, rud %.1f deg / throttle %.2f~%.2f\n', ...
        max(abs(rad2deg(R.da))), max(abs(rad2deg(R.de))), max(abs(rad2deg(R.dr))), ...
        min(R.thr), max(R.thr));
end

function stepInfo(lab, t, y, y0, yf, ts)
    if ts > t(end) || abs(yf - y0) < 1e-9, return; end
    idx = t >= ts;  tt = t(idx) - ts;  yy = y(idx);  A = yf - y0;
    n = (yy - y0) / A;
    i10 = find(n >= 0.1, 1);  i90 = find(n >= 0.9, 1);
    tr = NaN; if ~isempty(i10) && ~isempty(i90), tr = tt(i90) - tt(i10); end
    OS = max(0, (max(n) - 1) * 100);
    out = find(abs(n - 1) > 0.05, 1, 'last');
    tsl = NaN; if ~isempty(out) && out < numel(tt), tsl = tt(out + 1); end
    fprintf('  %s: 상승시간 %.1f s, 오버슈트 %.1f %%, 5%% 정착시간 %.1f s, 최종오차 %.3f\n', ...
        lab, tr, OS, tsl, yf - yy(end));
end
