%% init_problem2.m
% 문제 2: Guidance(Pursuit / PN / Hybrid) + Autopilot + SCAS 초기화
%  - problem2_main.slx 를 열 때(PostLoadFcn)와 Run 할 때마다(InitFcn) 자동 실행됨
%    (모델 콜백이 먼저 모델 폴더로 cd 하므로 어디서 열어도 동작)
%  - Autopilot/SCAS 게인은 문제 1과 동일 (뱅크 제한만 45 deg)

pdir = fileparts(mfilename('fullpath'));      % 이 파일이 있는 폴더 기준으로 로드
load(fullfile(pdir, 'AC_param.mat'));        % aircraft, state, thrustX
load(fullfile(pdir, 'trim_result.mat'));     % Xe0, Vb0, eul0, pqr0, ail/ele/rud/thr_cmd, trim

%% 트림값 (설계 기준점)
ail_trim = ail_cmd;          % [rad]
ele_trim = ele_cmd;          % [rad]
rud_trim = rud_cmd;          % [rad]
thr_trim = thr_cmd;          % [0~1]
th_trim  = eul0(2);          % [rad] 트림 피치각
h0       = -Xe0(3);          % [m]   트림 고도
V0       = norm(Vb0);        % [m/s] 트림 대기속도
psi0     = eul0(3);          % [rad] 초기 방위각

%% SAS (각속도 루프) : 조종면 = 트림 - K*(cmd - 측정)
%  (Beaver 계수 부호: Clda<0, Cmde<0, Cndr<0 이므로 '-' 부호)
Kp_sas   = 0.8;              % roll rate  -> aileron  [rad/(rad/s)]
Kq_sas   = 0.8;              % pitch rate -> elevator
Kr_sas   = 1.0;              % yaw rate   -> rudder (yaw damper)
tau_wo   = 1.0;              % [s] yaw damper washout 시정수 (정상선회 시 r 허용)
surf_lim = deg2rad(25);      % 조종면 포화 [rad]

%% CAS (자세 루프) : PI
Kphi  = 2.0;   KIphi = 0.0;  % phi   -> p_cmd
Kth   = 2.5;   KIth  = 0.5;  % theta -> q_cmd
p_lim = deg2rad(30);         % p_cmd 제한 [rad/s]
q_lim = deg2rad(10);         % q_cmd 제한 [rad/s]
Iphi_lim = deg2rad(20);      % 적분기 anti-windup 한계
Ith_lim  = deg2rad(20);

%% Autopilot
% 고도 -> theta_cmd : PI + 상승률 감쇠, 적분은 |e_h| < h_band 일 때만
Kh  = 0.004;   KIh = 0.0002;  Khd = 0.05;   h_band = 10;   % [m]
th_lim = deg2rad(15);        % theta_cmd = th_trim ± th_lim
Ih_lim = 500;                % 고도 적분기 한계 [m*s]
% 속도 -> throttle : PI
KV  = 0.12;    KIV = 0.008;
IV_lim = 0.5/KIV;            % 적분기 한계 (throttle ±0.5 분)
% 방위 -> phi_cmd : P + 선회율 감쇠  phi_cmd = Kpsi*e_psi - Kpsid*psidot
Kpsi  = 1.0;
Kpsid = 2.0;                 % [rad/(rad/s)] 방위 오버슈트 억제
phi_lim = deg2rad(45);       % 최대 뱅크각 (경로점 선회용, 문제 1은 30 deg)

%% Guidance (유도) 파라미터
% 경로점 [북쪽 N, 동쪽 E] [m]  (WP4 = 출발점)
WP = [ 800,  200;
      1000,  900;
       300, 1100;
         0,    0];
if ~(exist('keep_cmd', 'var') && keep_cmd)    % run_problem2 가 지정한 모드 유지
    guid_mode = 2;           % 1 = Pursuit, 2 = PN, 3 = Pursuit -> PN (Hybrid)
end
N_pn      = 3;               % PN 항법상수
R_acc     = 30;              % [m] 경로점 도달 반경
R_pass    = 150;             % [m] 이 반경 안에서 거리가 다시 멀어지면 통과로 판정
eps_sw    = 60;              % [deg] Hybrid: |eta|=|lambda-psi| > 60 deg 이면 Pursuit, 이내이면 PN (w12 강의 기준)
dt_g      = 0.01;            % [s] 유도 계산 주기
h_ref     = h0;              % [m]   유도 중 고도 명령 (트림 고도 유지)
V_ref     = V0;              % [m/s] 유도 중 속도 명령
guid_par  = [guid_mode, N_pn, R_acc, R_pass, eps_sw, dt_g, h_ref, V_ref];
