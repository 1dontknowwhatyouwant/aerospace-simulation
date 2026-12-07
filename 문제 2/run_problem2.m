%% run_problem2.m
% 문제 2: Pursuit / PN(N=3) / Pursuit->PN(Hybrid) 경로점 비행 비교
%  WP1(800,200) -> WP2(1000,900) -> WP3(300,1100) -> WP4(0,0), 출발점 (0,0) 북쪽 방향
%  결과 그래프는 '결과' 폴더에 PNG 로 저장

clear; clc; close all;
mdl = 'problem2_main';
load_system(mdl);
outdir = '결과';
if ~exist(outdir, 'dir'), mkdir(outdir); end

mname  = {'Pursuit', 'PN (N=3)', 'Pursuit \rightarrow PN (hybrid)'};
mfile  = {'Pursuit', 'PN', 'Hybrid'};
colors = {[0.85 0.33 0.10], [0 0.45 0.74], [0.93 0.69 0.13]};
Tsim   = 160;

Rs = cell(1, 3);
for m = 1:3
    init_problem2;
    guid_mode = m;
    guid_par  = [guid_mode, N_pn, R_acc, R_pass, eps_sw, dt_g, h_ref, V_ref];
    keep_cmd  = true;                    % 모델 InitFcn 이 유도 모드를 덮어쓰지 않도록
    fprintf('시뮬레이션: %s ...\n', mfile{m});
    out   = sim(mdl, 'StopTime', num2str(Tsim));
    Rs{m} = parseOut(out, size(WP, 1));
end

keep_cmd = false;                        % 이후 수동 Run 은 기본(PN) 사용

%% 1) 수평 궤적 비교 (과제 예시 그림 형식)
f = figure('Name', '경로점 비행 궤적', 'Position', [50 50 750 650]); hold on; grid on;
poly = [0 0; WP];
plot(poly(:,2), poly(:,1), 'k--o', 'MarkerFaceColor', 'k', 'MarkerSize', 5, 'LineWidth', 1);
h = gobjects(1, 3);
for m = 1:3
    R = Rs{m}; i = 1:R.iend;
    h(m) = plot(R.E(i), R.N(i), 'Color', colors{m}, 'LineWidth', 1.5);
end
for j = 1:size(WP, 1)
    text(WP(j,2) + 15, WP(j,1) + 15, sprintf('WP%d', j), 'FontWeight', 'bold');
end
plot(0, 0, 'o', 'MarkerFaceColor', [1 0.8 0], 'MarkerEdgeColor', 'k', 'MarkerSize', 8);
text(15, -40, 'Start');
axis equal; xlabel('E [m]'); ylabel('N [m]');
legend([findobj(gca, 'Type', 'line', 'LineStyle', '--'); h(:)], ...
       ['Waypoint polyline', mname], 'Location', 'northwest');
title('경로점 비행 궤적 비교');
exportgraphics(f, fullfile(outdir, '문제2_1_수평 궤적 비교.png'), 'Resolution', 200);

%% 2) 시간 응답 비교
f = figure('Name', '시간 응답 비교', 'Position', [100 50 900 800]);
lab = {'\phi [deg]', 'h [m]', 'V_T [m/s]', '현재 WP까지 거리 R [m]'};
for s = 1:4
    subplot(4, 1, s); hold on; grid on;
    for m = 1:3
        R = Rs{m}; i = 1:R.iend;
        switch s
            case 1, y = rad2deg(R.phi);
            case 2, y = R.h;
            case 3, y = R.V;
            case 4, y = R.Rwp;
        end
        plot(R.t(i), y(i), 'Color', colors{m}, 'LineWidth', 1.2);
    end
    ylabel(lab{s});
    if s == 1, legend(mname, 'Location', 'best'); title('유도 법칙별 시간 응답'); end
end
xlabel('t [s]');
exportgraphics(f, fullfile(outdir, '문제2_2_시간 응답 비교.png'), 'Resolution', 200);

%% 3) 유도법별 방위 명령 추종 (psi_cmd vs psi)
for m = 1:3
    R = Rs{m}; i = 1:R.iend;
    f = figure('Name', ['방위 추종 - ' mfile{m}], 'Position', [150 50 900 600]);
    subplot(3,1,1);
    psu = unwrap(R.psi(i));                       % ±180 경계 점프 제거
    plot(R.t(i), rad2deg(unwrapTo(R.psic(i), psu)), 'r--', ...
         R.t(i), rad2deg(psu), 'b', 'LineWidth', 1.2); grid on;
    ylabel('\psi [deg]'); legend('\psi_{cmd}', '\psi', 'Location', 'best');
    title([mname{m} ' - 방위 명령 추종']);
    subplot(3,1,2);
    plot(R.t(i), rad2deg(R.phic(i)), 'r--', R.t(i), rad2deg(R.phi(i)), 'b', 'LineWidth', 1.2); grid on;
    ylabel('\phi [deg]'); legend('\phi_{cmd}', '\phi', 'Location', 'best');
    subplot(3,1,3);
    stairs(R.t(i), R.k(i), 'k', 'LineWidth', 1.2); grid on; hold on;
    if m == 3, stairs(R.t(i), R.pn(i) * 0.5 + 0.25, 'm', 'LineWidth', 1); end
    ylabel('활성 WP'); xlabel('t [s]'); ylim([0 size(WP,1) + 0.5]);
    if m == 3, legend('WP 번호', 'PN 사용(0.75)', 'Location', 'best'); end
    exportgraphics(f, fullfile(outdir, ['문제2_3_방위 추종_' mfile{m} '.png']), 'Resolution', 200);
end

%% 4) 성능 지표
fprintf('\n=============== 문제 2 성능 비교 ===============\n');
fprintf('%-10s | %8s %8s %8s %8s | %8s | %8s\n', '유도법', 'WP1', 'WP2', 'WP3', 'WP4', ...
        '비행시간', '최대뱅크');
miss = zeros(3, size(WP, 1));
for m = 1:3
    R = Rs{m};
    for j = 1:size(WP, 1)
        sel = R.k == j;
        if any(sel), miss(m, j) = min(R.Rwp(sel)); else, miss(m, j) = NaN; end
    end
    fprintf('%-10s | %7.1fm %7.1fm %7.1fm %7.1fm | %7.1fs | %6.1fdeg\n', mfile{m}, ...
        miss(m, :), R.t(R.iend), max(abs(rad2deg(R.phi(1:R.iend)))));
end
fprintf('(WP 열: 각 경로점 최소 접근거리 = miss distance)\n');

f = figure('Name', 'Miss distance', 'Position', [200 50 700 400]);
hb = bar(miss'); grid on;
for m = 1:3, hb(m).FaceColor = colors{m}; end
set(gca, 'XTickLabel', compose('WP%d', 1:size(WP,1)));
ylabel('최소 접근거리 [m]'); legend(mname, 'Location', 'best');
title('경로점별 miss distance');
exportgraphics(f, fullfile(outdir, '문제2_4_경로점별 최소 접근거리.png'), 'Resolution', 200);

%% ================= 함수 =================
function R = parseOut(out, nW)
    t = out.tout;  y = out.yout;
    % Out3 Xe(7:9) Out4 eul(10:12) Out5 Vb(13:15) Out6 wb(16:18)
    % Out7 log_cmd(19:29) Out8 log_guid(30:33)
    R.t = t;
    R.N = y(:,7);  R.E = y(:,8);  R.h = -y(:,9);
    R.phi = y(:,10); R.th = y(:,11); R.psi = y(:,12);
    R.V = vecnorm(y(:,13:15), 2, 2);
    R.psic = y(:,21); R.phic = y(:,22);
    R.k = y(:,30); R.lam = y(:,31); R.Rwp = y(:,32); R.pn = y(:,33);
    % 마지막 경로점(WP4) 최근접 후 5초까지만 표시
    i4 = find(R.k == nW);
    if isempty(i4)
        R.iend = numel(t);
    else
        [~, imin] = min(R.Rwp(i4));
        R.iend = min(numel(t), find(t >= t(i4(imin)) + 5, 1));
        if isempty(R.iend), R.iend = numel(t); end
    end
end

function a = unwrapTo(a, ref)
    % 명령 방위를 실제 방위와 같은 2pi 구간으로 맞춤 (그래프용)
    a = ref + atan2(sin(a - ref), cos(a - ref));
end
