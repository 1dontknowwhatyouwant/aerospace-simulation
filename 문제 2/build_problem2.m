%% build_problem2.m
% 문제 2: 동역학 모델(fw_model.slx)에 Autopilot / CAS / SAS 와
%         Guidance(Pursuit / PN / Hybrid)를 연결한 problem2_main.slx 를 자동 생성
%         ※ 문제 1 폴더 없이 이 폴더만으로 독립 실행 가능
%
%   [N, E, h]_cmd(경로점) -(+)-> e_G = [N_cmd-N; E_cmd-E; h_cmd-h] -> Guidance (과제 블록선도)
%   Guidance -> [h, V_T, psi]_cmd -(+)-> e_AP -> Autopilot
%   -> [phi,theta]_cmd -(+)-> e_CAS -> CAS -> [p,q]_cmd, r_cmd=0 -(+)-> e_SAS -> SAS -> UAV
%   Autopilot -> Throttle -> UAV
%   (Autopilot / CAS / SAS 구조와 게인은 문제 1과 동일, 뱅크 제한만 45 deg)
%
% 실행 전 같은 폴더에: fw_model.slx, AC_param.mat, trim_result.mat, init_problem2.m

clear; clc;
src = 'fw_model';
mdl = 'problem2_main';

%% 0) 기존 모델 정리 후 fw_model 복사
if bdIsLoaded(mdl), close_system(mdl, 0); end
if exist([mdl '.slx'], 'file'), delete([mdl '.slx']); end
if bdIsLoaded(src), close_system(src, 0); end
load_system(src);
save_system(src, mdl);             % fw_model -> problem2_main 로 복사
init_problem2;                     % 게인/트림/유도 변수를 base workspace 에 로드

%% 1) 조종 입력 상수 -> From 블록 (제어기 출력 받기)
replaceWithFrom(mdl, 'Constant',  'Aerodynamic Model/10', 'da_sig');   % aileron
replaceWithFrom(mdl, 'Constant1', 'Aerodynamic Model/11', 'de_sig');   % elevator
replaceWithFrom(mdl, 'Constant2', 'Aerodynamic Model/12', 'dr_sig');   % rudder
replaceWithFrom(mdl, 'Constant3', 'Propulsion/1',         'thr_sig');  % throttle

% 6DOF 1번 출력(V_e, NED 속도) Terminator -> Goto (상승률 계산용)
pos = get_param([mdl '/Terminator2'], 'Position');
delete_line(mdl, '6DOF (Euler Angles)/1', 'Terminator2/1');
delete_block([mdl '/Terminator2']);
B([mdl '/Goto_Ve'], 'simulink/Signal Routing/Goto', pos, 'GotoTag', 'Ve_mps');
L(mdl, '6DOF (Euler Angles)/1', 'Goto_Ve/1');

%% 2) 제어기 서브시스템 생성
buildAutopilot([mdl '/Autopilot'], [700 1100 820 1200]);
buildCAS([mdl '/CAS'],             [1050 1100 1150 1160]);
buildSAS([mdl '/SAS'],             [1400 1100 1500 1180]);

%% 3) 명령 입력 Mux (Guidance 출력 [h; V; psi]_cmd 가 들어옴)
B([mdl '/Mux_cmd'], 'simulink/Signal Routing/Mux', [160 1035 165 1195], 'Inputs', '3');

%% 4) Autopilot 피드백 [h; V_T; psi]
B([mdl '/From_Ze'],  'simulink/Signal Routing/From', [60 1260 130 1280], 'GotoTag', 'Ze_m');
B([mdl '/neg_h'],    'simulink/Math Operations/Gain', [160 1255 200 1285], 'Gain', '-1');
B([mdl '/From_u'],   'simulink/Signal Routing/From', [60 1310 130 1330], 'GotoTag', 'u_mps');
B([mdl '/From_v'],   'simulink/Signal Routing/From', [60 1340 130 1360], 'GotoTag', 'v_mps');
B([mdl '/From_w'],   'simulink/Signal Routing/From', [60 1370 130 1390], 'GotoTag', 'w_mps');
B([mdl '/Mux_uvw'],  'simulink/Signal Routing/Mux', [160 1305 165 1395], 'Inputs', '3');
B([mdl '/V_T'],      'simulink/User-Defined Functions/Fcn', [200 1335 300 1365], ...
  'Expr', 'sqrt(u(1)^2+u(2)^2+u(3)^2)');
B([mdl '/From_psi'], 'simulink/Signal Routing/From', [60 1420 130 1440], 'GotoTag', 'psi_rad');
B([mdl '/Mux_APmeas'], 'simulink/Signal Routing/Mux', [340 1250 345 1445], 'Inputs', '3');
L(mdl, 'From_Ze/1', 'neg_h/1');
L(mdl, 'From_u/1', 'Mux_uvw/1'); L(mdl, 'From_v/1', 'Mux_uvw/2'); L(mdl, 'From_w/1', 'Mux_uvw/3');
L(mdl, 'Mux_uvw/1', 'V_T/1');
L(mdl, 'neg_h/1',    'Mux_APmeas/1');
L(mdl, 'V_T/1',      'Mux_APmeas/2');
L(mdl, 'From_psi/1', 'Mux_APmeas/3');

B([mdl '/Sum_AP'], 'simulink/Math Operations/Sum', [450 1125 480 1155], 'Inputs', '+-');
L(mdl, 'Mux_cmd/1',    'Sum_AP/1');
L(mdl, 'Mux_APmeas/1', 'Sum_AP/2');
L(mdl, 'Sum_AP/1',     'Autopilot/1');

% 상승률 hdot = -V_e(3)
B([mdl '/From_Ve'], 'simulink/Signal Routing/From', [450 1200 520 1220], 'GotoTag', 'Ve_mps');
B([mdl '/hdot'],    'simulink/User-Defined Functions/Fcn', [560 1195 640 1225], 'Expr', '-u(3)');
L(mdl, 'From_Ve/1', 'hdot/1');
L(mdl, 'hdot/1',    'Autopilot/2');

% 방위각 변화율 psidot = (q sin(phi) + r cos(phi)) / cos(theta)  (방위 루프 감쇠용)
B([mdl '/From_q2'],  'simulink/Signal Routing/From', [450 1250 520 1270], 'GotoTag', 'q_radps');
B([mdl '/From_r2'],  'simulink/Signal Routing/From', [450 1280 520 1300], 'GotoTag', 'r_radps');
B([mdl '/From_phi2'],'simulink/Signal Routing/From', [450 1310 520 1330], 'GotoTag', 'phi_rad');
B([mdl '/From_th2'], 'simulink/Signal Routing/From', [450 1340 520 1360], 'GotoTag', 'theta_rad');
B([mdl '/Mux_psid'], 'simulink/Signal Routing/Mux', [540 1245 545 1365], 'Inputs', '4');
B([mdl '/psidot'],   'simulink/User-Defined Functions/Fcn', [570 1290 690 1320], ...
  'Expr', '(u(1)*sin(u(3))+u(2)*cos(u(3)))/cos(u(4))');
L(mdl, 'From_q2/1', 'Mux_psid/1'); L(mdl, 'From_r2/1', 'Mux_psid/2');
L(mdl, 'From_phi2/1', 'Mux_psid/3'); L(mdl, 'From_th2/1', 'Mux_psid/4');
L(mdl, 'Mux_psid/1', 'psidot/1');
L(mdl, 'psidot/1', 'Autopilot/3');

% Throttle 출력
B([mdl '/Goto_thr'], 'simulink/Signal Routing/Goto', [870 1180 940 1200], 'GotoTag', 'thr_sig');
L(mdl, 'Autopilot/2', 'Goto_thr/1');

%% 5) CAS 피드백 [phi; theta]
B([mdl '/From_phi'],   'simulink/Signal Routing/From', [800 1250 870 1270], 'GotoTag', 'phi_rad');
B([mdl '/From_theta'], 'simulink/Signal Routing/From', [800 1290 870 1310], 'GotoTag', 'theta_rad');
B([mdl '/Mux_CASmeas'], 'simulink/Signal Routing/Mux', [900 1245 905 1315], 'Inputs', '2');
L(mdl, 'From_phi/1',   'Mux_CASmeas/1');
L(mdl, 'From_theta/1', 'Mux_CASmeas/2');
B([mdl '/Sum_CAS'], 'simulink/Math Operations/Sum', [960 1115 990 1145], 'Inputs', '+-');
L(mdl, 'Autopilot/1',   'Sum_CAS/1');
L(mdl, 'Mux_CASmeas/1', 'Sum_CAS/2');
L(mdl, 'Sum_CAS/1',     'CAS/1');

%% 6) SAS 피드백 [p; q; r], r_cmd = 0
B([mdl '/r_cmd'], 'simulink/Sources/Constant', [1150 1180 1180 1200], 'Value', '0');
B([mdl '/Mux_SAScmd'], 'simulink/Signal Routing/Mux', [1210 1110 1215 1205], 'Inputs', '[2 1]');
L(mdl, 'CAS/1',   'Mux_SAScmd/1');
L(mdl, 'r_cmd/1', 'Mux_SAScmd/2');
B([mdl '/From_p'], 'simulink/Signal Routing/From', [1150 1250 1220 1270], 'GotoTag', 'p_radps');
B([mdl '/From_q'], 'simulink/Signal Routing/From', [1150 1280 1220 1300], 'GotoTag', 'q_radps');
B([mdl '/From_r'], 'simulink/Signal Routing/From', [1150 1310 1220 1330], 'GotoTag', 'r_radps');
B([mdl '/Mux_SASmeas'], 'simulink/Signal Routing/Mux', [1250 1245 1255 1335], 'Inputs', '3');
L(mdl, 'From_p/1', 'Mux_SASmeas/1');
L(mdl, 'From_q/1', 'Mux_SASmeas/2');
L(mdl, 'From_r/1', 'Mux_SASmeas/3');
B([mdl '/Sum_SAS'], 'simulink/Math Operations/Sum', [1310 1125 1340 1155], 'Inputs', '+-');
L(mdl, 'Mux_SAScmd/1',  'Sum_SAS/1');
L(mdl, 'Mux_SASmeas/1', 'Sum_SAS/2');
L(mdl, 'Sum_SAS/1',     'SAS/1');

B([mdl '/Goto_da'], 'simulink/Signal Routing/Goto', [1560 1100 1630 1120], 'GotoTag', 'da_sig');
B([mdl '/Goto_de'], 'simulink/Signal Routing/Goto', [1560 1130 1630 1150], 'GotoTag', 'de_sig');
B([mdl '/Goto_dr'], 'simulink/Signal Routing/Goto', [1560 1160 1630 1180], 'GotoTag', 'dr_sig');
L(mdl, 'SAS/1', 'Goto_da/1');
L(mdl, 'SAS/2', 'Goto_de/1');
L(mdl, 'SAS/3', 'Goto_dr/1');

%% 7) 로깅용 Goto (명령 신호) + 출력 포트
B([mdl '/Goto_cmdAP'],  'simulink/Signal Routing/Goto', [200 980 270 1000],   'GotoTag', 'cmd_AP');
B([mdl '/Goto_cmdCAS'], 'simulink/Signal Routing/Goto', [880 1040 950 1060],  'GotoTag', 'cmd_CAS');
B([mdl '/Goto_cmdSAS'], 'simulink/Signal Routing/Goto', [1200 1040 1270 1060],'GotoTag', 'cmd_SAS');
L(mdl, 'Mux_cmd/1',   'Goto_cmdAP/1');
L(mdl, 'Autopilot/1', 'Goto_cmdCAS/1');
L(mdl, 'CAS/1',       'Goto_cmdSAS/1');

tags = {'cmd_AP','cmd_CAS','cmd_SAS','da_sig','de_sig','dr_sig','thr_sig'};
for k = 1:numel(tags)
    y = 1500 + 30*(k-1);
    B([mdl '/Log_' tags{k}], 'simulink/Signal Routing/From', [1300 y 1380 y+20], 'GotoTag', tags{k});
end
B([mdl '/Mux_log'], 'simulink/Signal Routing/Mux', [1420 1495 1425 1705], 'Inputs', '[3 2 2 1 1 1 1]');
for k = 1:numel(tags)
    L(mdl, ['Log_' tags{k} '/1'], sprintf('Mux_log/%d', k));
end
B([mdl '/log_cmd'], 'simulink/Sinks/Out1', [1470 1590 1500 1604]);
L(mdl, 'Mux_log/1', 'log_cmd/1');

%% 8) 경로점 명령 + 합산점 + Guidance (과제 블록선도 형태)
%   [N; E; h]_cmd (현재 경로점) -(+)-> e = [N_cmd - N; E_cmd - E; h_cmd - h] -> Guidance
%                 [N; E; h] -(-)---^
gsys = [mdl '/Guidance'];
buildGuidance(gsys, [-120 1040 20 1200]);

% 현재 경로점 번호 k : Guidance 출력(guid_info(1))을 1 스텝 지연해서 사용 (대수 루프 방지)
B([mdl '/From_guid_k'], 'simulink/Signal Routing/From', [-760 880 -690 900], 'GotoTag', 'guid_info');
B([mdl '/Demux_k'],     'simulink/Signal Routing/Demux', [-670 870 -665 910], 'Outputs', '[1 3]');
B([mdl '/Term_k'],      'simulink/Sinks/Terminator', [-640 900 -620 920]);
B([mdl '/k_delay'],     'simulink/Discrete/Unit Delay', [-640 860 -600 890], ...
  'InitialCondition', '1', 'SampleTime', 'dt_g');
L(mdl, 'From_guid_k/1', 'Demux_k/1');
L(mdl, 'Demux_k/1', 'k_delay/1');
L(mdl, 'Demux_k/2', 'Term_k/1');

% 경로점 명령 [N_cmd; E_cmd; h_cmd] = [WP(k,:)'; h_ref]
B([mdl '/WP_tab'],   'simulink/Sources/Constant', [-640 920 -580 940], 'Value', 'WP');
B([mdl '/h_ref_c'],  'simulink/Sources/Constant', [-640 960 -580 980], 'Value', 'h_ref');
B([mdl '/WP_cmd'],   'simulink/User-Defined Functions/MATLAB Function', [-540 860 -420 990]);
setMLFcode([mdl '/WP_cmd'], wpCmdCode());
L(mdl, 'k_delay/1', 'WP_cmd/1');
L(mdl, 'WP_tab/1',  'WP_cmd/2');
L(mdl, 'h_ref_c/1', 'WP_cmd/3');

% 측정값 [N; E; h]
B([mdl '/From_N'],   'simulink/Signal Routing/From', [-640 1020 -570 1040], 'GotoTag', 'Xe_m');
B([mdl '/From_E'],   'simulink/Signal Routing/From', [-640 1060 -570 1080], 'GotoTag', 'Ye_m');
B([mdl '/From_Ze_g'],'simulink/Signal Routing/From', [-640 1100 -570 1120], 'GotoTag', 'Ze_m');
B([mdl '/neg_h_g'],  'simulink/Math Operations/Gain', [-550 1095 -510 1125], 'Gain', '-1');
B([mdl '/Mux_Gmeas'],'simulink/Signal Routing/Mux', [-480 1015 -475 1125], 'Inputs', '3');
L(mdl, 'From_Ze_g/1', 'neg_h_g/1');
L(mdl, 'From_N/1',  'Mux_Gmeas/1');
L(mdl, 'From_E/1',  'Mux_Gmeas/2');
L(mdl, 'neg_h_g/1', 'Mux_Gmeas/3');

% 합산점 : e = cmd - 측정
B([mdl '/Sum_G'], 'simulink/Math Operations/Sum', [-360 1040 -330 1070], 'Inputs', '+-');
B([mdl '/WP_reshape'], 'simulink/Math Operations/Reshape', [-405 910 -380 940], ...
  'OutputDimensionality', '1-D array');      % 3x1 -> 1-D (측정 Mux 와 차원 일치)
L(mdl, 'WP_cmd/1',     'WP_reshape/1');
L(mdl, 'WP_reshape/1', 'Sum_G/1');
L(mdl, 'Mux_Gmeas/1', 'Sum_G/2');

B([mdl '/From_Ve_g'], 'simulink/Signal Routing/From', [-330 1130 -260 1150], 'GotoTag', 'Ve_mps');
B([mdl '/From_psi_g'],'simulink/Signal Routing/From', [-330 1170 -260 1190], 'GotoTag', 'psi_rad');
L(mdl, 'Sum_G/1',      'Guidance/1');
L(mdl, 'From_Ve_g/1',  'Guidance/2');
L(mdl, 'From_psi_g/1', 'Guidance/3');
L(mdl, 'Guidance/1', 'Mux_cmd/1');     % h_cmd
L(mdl, 'Guidance/2', 'Mux_cmd/2');     % V_T,cmd
L(mdl, 'Guidance/3', 'Mux_cmd/3');     % psi_cmd

%% 9) 유도 정보 로깅 [WP번호, LOS각 lambda, 거리 R, PN사용여부]
B([mdl '/Goto_guid'], 'simulink/Signal Routing/Goto', [60 1220 130 1240], 'GotoTag', 'guid_info');
L(mdl, 'Guidance/4', 'Goto_guid/1');
B([mdl '/Log_guid'], 'simulink/Signal Routing/From', [1300 1740 1380 1760], 'GotoTag', 'guid_info');
B([mdl '/log_guid'], 'simulink/Sinks/Out1', [1470 1743 1500 1757]);
L(mdl, 'Log_guid/1', 'log_guid/1');

%% 10) 콜백/설정 저장 (모델 폴더로 이동 후 init_problem2 실행)
set_param(mdl, 'PreLoadFcn', '', ...
    'PostLoadFcn', 'cd(fileparts(get_param(bdroot,''FileName''))); init_problem2;', ...
    'InitFcn',     'cd(fileparts(get_param(bdroot,''FileName''))); init_problem2;');
set_param(mdl, 'StopTime', '160');
save_system(mdl);
fprintf('problem2_main.slx 생성 완료 (log_cmd = Out%s, log_guid = Out%s)\n', ...
    get_param([mdl '/log_cmd'], 'Port'), get_param([mdl '/log_guid'], 'Port'));
open_system(mdl);

%% ===================== 서브시스템 생성 함수 =====================
function buildAutopilot(sys, pos)
    add_block('built-in/Subsystem', sys, 'Position', pos);
    B([sys '/e_AP'], 'built-in/Inport',  [30 100 60 114]);
    B([sys '/hdot'], 'built-in/Inport',  [30 330 60 344], 'Port', '2');
    B([sys '/psidot'], 'built-in/Inport', [30 380 60 394], 'Port', '3');
    B([sys '/Demux'], 'simulink/Signal Routing/Demux', [100 60 105 220], 'Outputs', '3');
    L(sys, 'e_AP/1', 'Demux/1');

    % --- 고도 -> theta_cmd
    B([sys '/Kh'],    'simulink/Math Operations/Gain', [220 30 270 60], 'Gain', 'Kh');
    B([sys '/band'],  'simulink/User-Defined Functions/Fcn', [160 90 280 120], ...
      'Expr', 'u(1)*(abs(u(1))<h_band)');
    B([sys '/Int_h'], 'simulink/Continuous/Integrator', [310 90 340 120], ...
      'LimitOutput', 'on', 'UpperSaturationLimit', 'Ih_lim', 'LowerSaturationLimit', '-Ih_lim');
    B([sys '/KIh'],   'simulink/Math Operations/Gain', [370 90 420 120], 'Gain', 'KIh');
    B([sys '/Khd'],   'simulink/Math Operations/Gain', [220 320 270 350], 'Gain', 'Khd');
    B([sys '/th_trim'], 'simulink/Sources/Constant', [370 10 420 30], 'Value', 'th_trim');
    B([sys '/Sum_th'], 'simulink/Math Operations/Sum', [470 20 500 130], 'Inputs', '+++-');
    B([sys '/Sat_th'], 'simulink/Discontinuities/Saturation', [530 60 570 90], ...
      'UpperLimit', 'th_trim+th_lim', 'LowerLimit', 'th_trim-th_lim');
    L(sys, 'Demux/1', 'Kh/1');
    L(sys, 'Demux/1', 'band/1');
    L(sys, 'band/1', 'Int_h/1');
    L(sys, 'Int_h/1', 'KIh/1');
    L(sys, 'hdot/1', 'Khd/1');
    L(sys, 'th_trim/1', 'Sum_th/1');
    L(sys, 'Kh/1',  'Sum_th/2');
    L(sys, 'KIh/1', 'Sum_th/3');
    L(sys, 'Khd/1', 'Sum_th/4');
    L(sys, 'Sum_th/1', 'Sat_th/1');

    % --- 속도 -> throttle
    B([sys '/KV'],    'simulink/Math Operations/Gain', [220 150 270 180], 'Gain', 'KV');
    B([sys '/Int_V'], 'simulink/Continuous/Integrator', [220 200 250 230], ...
      'LimitOutput', 'on', 'UpperSaturationLimit', 'IV_lim', 'LowerSaturationLimit', '-IV_lim');
    B([sys '/KIV'],   'simulink/Math Operations/Gain', [280 200 330 230], 'Gain', 'KIV');
    B([sys '/thr_trim'], 'simulink/Sources/Constant', [370 240 420 260], 'Value', 'thr_trim');
    B([sys '/Sum_V'], 'simulink/Math Operations/Sum', [470 160 500 260], 'Inputs', '+++');
    B([sys '/Sat_thr'], 'simulink/Discontinuities/Saturation', [530 195 570 225], ...
      'UpperLimit', '1', 'LowerLimit', '0');
    L(sys, 'Demux/2', 'KV/1');
    L(sys, 'Demux/2', 'Int_V/1');
    L(sys, 'Int_V/1', 'KIV/1');
    L(sys, 'KV/1',  'Sum_V/1');
    L(sys, 'KIV/1', 'Sum_V/2');
    L(sys, 'thr_trim/1', 'Sum_V/3');
    L(sys, 'Sum_V/1', 'Sat_thr/1');

    % --- 방위 -> phi_cmd : Kpsi*wrap(e_psi) - Kpsid*psidot
    B([sys '/wrap'], 'simulink/User-Defined Functions/Fcn', [160 270 290 300], ...
      'Expr', 'atan2(sin(u(1)),cos(u(1)))');
    B([sys '/Kpsi'], 'simulink/Math Operations/Gain', [320 270 370 300], 'Gain', 'Kpsi');
    B([sys '/Kpsid'], 'simulink/Math Operations/Gain', [320 370 370 400], 'Gain', 'Kpsid');
    B([sys '/Sum_psi'], 'simulink/Math Operations/Sum', [400 280 430 340], 'Inputs', '+-');
    B([sys '/Sat_phi'], 'simulink/Discontinuities/Saturation', [460 295 500 325], ...
      'UpperLimit', 'phi_lim', 'LowerLimit', '-phi_lim');
    L(sys, 'Demux/3', 'wrap/1');
    L(sys, 'wrap/1', 'Kpsi/1');
    L(sys, 'psidot/1', 'Kpsid/1');
    L(sys, 'Kpsi/1',  'Sum_psi/1');
    L(sys, 'Kpsid/1', 'Sum_psi/2');
    L(sys, 'Sum_psi/1', 'Sat_phi/1');

    % --- 출력
    B([sys '/Mux_att'], 'simulink/Signal Routing/Mux', [620 60 625 300], 'Inputs', '2');
    L(sys, 'Sat_phi/1', 'Mux_att/1');
    L(sys, 'Sat_th/1',  'Mux_att/2');
    B([sys '/att_cmd'],  'built-in/Outport', [670 170 700 184]);
    B([sys '/Throttle'], 'built-in/Outport', [670 200 700 214], 'Port', '2');
    L(sys, 'Mux_att/1', 'att_cmd/1');
    L(sys, 'Sat_thr/1', 'Throttle/1');
end

function buildCAS(sys, pos)
    add_block('built-in/Subsystem', sys, 'Position', pos);
    B([sys '/e_CAS'], 'built-in/Inport', [30 120 60 134]);
    B([sys '/Demux'], 'simulink/Signal Routing/Demux', [100 60 105 200], 'Outputs', '2');
    L(sys, 'e_CAS/1', 'Demux/1');
    names = {'phi','th'};  kp = {'Kphi','Kth'};  ki = {'KIphi','KIth'};
    ilim = {'Iphi_lim','Ith_lim'};  olim = {'p_lim','q_lim'};
    for k = 1:2
        y = 40 + 120*(k-1);
        B([sys '/P_' names{k}],   'simulink/Math Operations/Gain', [180 y 230 y+30], 'Gain', kp{k});
        B([sys '/Int_' names{k}], 'simulink/Continuous/Integrator', [180 y+50 210 y+80], ...
          'LimitOutput', 'on', 'UpperSaturationLimit', ilim{k}, 'LowerSaturationLimit', ['-' ilim{k}]);
        B([sys '/I_' names{k}],   'simulink/Math Operations/Gain', [240 y+50 290 y+80], 'Gain', ki{k});
        B([sys '/Sum_' names{k}], 'simulink/Math Operations/Sum', [330 y+20 360 y+60], 'Inputs', '++');
        B([sys '/Sat_' names{k}], 'simulink/Discontinuities/Saturation', [390 y+25 430 y+55], ...
          'UpperLimit', olim{k}, 'LowerLimit', ['-' olim{k}]);
        L(sys, sprintf('Demux/%d', k), ['P_' names{k} '/1']);
        L(sys, sprintf('Demux/%d', k), ['Int_' names{k} '/1']);
        L(sys, ['Int_' names{k} '/1'], ['I_' names{k} '/1']);
        L(sys, ['P_' names{k} '/1'], ['Sum_' names{k} '/1']);
        L(sys, ['I_' names{k} '/1'], ['Sum_' names{k} '/2']);
        L(sys, ['Sum_' names{k} '/1'], ['Sat_' names{k} '/1']);
    end
    B([sys '/Mux_pq'], 'simulink/Signal Routing/Mux', [480 60 485 220], 'Inputs', '2');
    L(sys, 'Sat_phi/1', 'Mux_pq/1');
    L(sys, 'Sat_th/1',  'Mux_pq/2');
    B([sys '/pq_cmd'], 'built-in/Outport', [530 133 560 147]);
    L(sys, 'Mux_pq/1', 'pq_cmd/1');
end

function buildSAS(sys, pos)
    add_block('built-in/Subsystem', sys, 'Position', pos);
    B([sys '/e_SAS'], 'built-in/Inport', [30 140 60 154]);
    B([sys '/Demux'], 'simulink/Signal Routing/Demux', [100 60 105 240], 'Outputs', '3');
    L(sys, 'e_SAS/1', 'Demux/1');
    % 축별: 조종면 = trim - K * e
    ax   = {'p','q','r'};
    K    = {'Kp_sas','Kq_sas','Kr_sas'};
    trim = {'ail_trim','ele_trim','rud_trim'};
    outn = {'aileron','elevator','rudder'};
    for k = 1:3
        y = 30 + 100*(k-1);
        src = sprintf('Demux/%d', k);
        if k == 3   % yaw damper washout: s*tau/(s*tau+1)
            B([sys '/washout'], 'simulink/Continuous/Transfer Fcn', [150 y 230 y+30], ...
              'Numerator', '[tau_wo 0]', 'Denominator', '[tau_wo 1]');
            L(sys, src, 'washout/1');
            src = 'washout/1';
        end
        B([sys '/K_' ax{k}],    'simulink/Math Operations/Gain', [260 y 310 y+30], 'Gain', K{k});
        B([sys '/trim_' ax{k}], 'simulink/Sources/Constant', [260 y+45 310 y+65], 'Value', trim{k});
        B([sys '/Sum_' ax{k}],  'simulink/Math Operations/Sum', [350 y+10 380 y+60], 'Inputs', '-+');
        B([sys '/Sat_' ax{k}],  'simulink/Discontinuities/Saturation', [410 y+20 450 y+50], ...
          'UpperLimit', 'surf_lim', 'LowerLimit', '-surf_lim');
        B([sys '/' outn{k}],    'built-in/Outport', [490 y+28 520 y+42], 'Port', num2str(k));
        L(sys, src, ['K_' ax{k} '/1']);
        L(sys, ['K_' ax{k} '/1'],    ['Sum_' ax{k} '/1']);
        L(sys, ['trim_' ax{k} '/1'], ['Sum_' ax{k} '/2']);
        L(sys, ['Sum_' ax{k} '/1'],  ['Sat_' ax{k} '/1']);
        L(sys, ['Sat_' ax{k} '/1'],  [outn{k} '/1']);
    end
end

%% ===================== Guidance 서브시스템 =====================
function buildGuidance(sys, pos)
    add_block('built-in/Subsystem', sys, 'Position', pos);
    B([sys '/e_G'], 'built-in/Inport', [20  60  50  74]);              % [N_cmd-N; E_cmd-E; h_cmd-h]
    B([sys '/Ve'],  'built-in/Inport', [20 120  50 134], 'Port', '2'); % NED 속도
    B([sys '/psi'], 'built-in/Inport', [20 160  50 174], 'Port', '3'); % 방위각

    % 입력 묶기 u = [eN eE eh vN vE vD psi] -> 유도 주기 dt_g 로 샘플링
    B([sys '/Mux_in'], 'simulink/Signal Routing/Mux', [90 30 95 185], 'Inputs', '[3 3 1]');
    B([sys '/ZOH'],    'simulink/Discrete/Zero-Order Hold', [130 90 165 125], 'SampleTime', 'dt_g');
    B([sys '/WP'],        'simulink/Sources/Constant', [130 160 190 180], 'Value', 'WP');
    B([sys '/guid_par'],  'simulink/Sources/Constant', [130 200 190 220], 'Value', 'guid_par');
    B([sys '/guidance_law'], 'simulink/User-Defined Functions/MATLAB Function', [230 90 360 220]);
    setMLFcode([sys '/guidance_law'], guidanceCode());

    L(sys, 'e_G/1', 'Mux_in/1');
    L(sys, 'Ve/1',  'Mux_in/2');
    L(sys, 'psi/1', 'Mux_in/3');
    L(sys, 'Mux_in/1',   'ZOH/1');
    L(sys, 'ZOH/1',      'guidance_law/1');
    L(sys, 'WP/1',       'guidance_law/2');
    L(sys, 'guid_par/1', 'guidance_law/3');

    % MATLAB Function 출력(7x1 행렬)을 1-D 벡터로 변환 (루트 출력 'Array' 저장용)
    B([sys '/Reshape'], 'simulink/Math Operations/Reshape', [370 140 395 170], ...
      'OutputDimensionality', '1-D array');
    B([sys '/Demux_out'], 'simulink/Signal Routing/Demux', [410 80 415 230], 'Outputs', '[1 1 1 4]');
    L(sys, 'guidance_law/1', 'Reshape/1');
    L(sys, 'Reshape/1', 'Demux_out/1');
    outn = {'h_cmd', 'V_cmd', 'psi_cmd', 'guid_info'};
    for k = 1:4
        y = 80 + 40*(k-1);
        B([sys '/' outn{k}], 'built-in/Outport', [450 y 480 y+14], 'Port', num2str(k));
        L(sys, sprintf('Demux_out/%d', k), [outn{k} '/1']);
    end
end

function c = wpCmdCode()
c = strjoin({
'function y = wp_cmd(k, WP, h_ref)'
'%#codegen'
'% 현재 경로점 명령 [N_cmd; E_cmd; h_cmd]  (k = 현재 경로점 번호)'
'kk = min(max(round(k), 1), size(WP, 1));'
'y = [WP(kk,1); WP(kk,2); h_ref];'
}, newline);
end

function setMLFcode(blk, code)
    rt = sfroot;
    ch = rt.find('-isa', 'Stateflow.EMChart', 'Path', blk);
    ch.Script = code;
end

function c = guidanceCode()
c = strjoin({
'function y = guidance_law(u, WP, par)'
'%#codegen'
'% 경로점 유도 법칙'
'%  u   = [eN eE eh vN vE vD psi]'
'%        eN, eE, eh : 합산점 출력 e = [N_cmd-N; E_cmd-E; h_cmd-h] [m]'
'%        vN, vE, vD : NED 속도 [m/s],  psi : 방위각 [rad]'
'%  WP  = [N E] 경로점 행렬'
'%  par = [mode N_pn R_acc R_pass eps_sw dt h_ref V_ref]'
'%        mode 1 = Pursuit : psi_cmd = lambda (LOS각)'
'%        mode 2 = PN      : a = N*Vc*dlambda/dt,  d(psi_cmd)/dt = a/V'
'%        mode 3 = Hybrid  : |lambda-psi| > eps_sw 이면 Pursuit, 이내이면 PN'
'%  y   = [h_cmd V_cmd psi_cmd k lambda R pn_on]'
'persistent k psic pn_on Rprev done'
'if isempty(k)'
'    k = 1; psic = u(7); pn_on = 0; Rprev = 1e9; done = 0;'
'end'
'mode = par(1); Nn = par(2); Racc = par(3); Rpass = par(4);'
'epsw = par(5)*pi/180; dt = par(6);'
'vN = u(4); vE = u(5); psi = u(7);'
'nW = size(WP, 1);'
''
'% --- 현재 경로점까지 상대 위치 = 합산점 출력 (Lon_cmd-Lon, Lat_cmd-Lat 에 해당)'
'rN = u(1);  rE = u(2);  R = sqrt(rN^2 + rE^2);'
''
'% --- 경로점 전환: 도달 반경 안 또는 근접 후 멀어지기 시작하면 통과'
'if done == 0'
'    if R < Racc || (R < Rpass && R > Rprev)'
'        if k < nW'
'            Np = WP(k,1) - rN;  Ep = WP(k,2) - rE;     % 현재 위치 복원'
'            k = k + 1; pn_on = 0; Rprev = 1e9; psic = psi;'
'            rN = WP(k,1) - Np;  rE = WP(k,2) - Ep;  R = sqrt(rN^2 + rE^2);'
'        else'
'            done = 1;'
'        end'
'    else'
'        Rprev = R;'
'    end'
'end'
''
'% --- LOS 각, LOS 각속도, 접근 속도 (정지 표적: 상대속도 = -기체속도)'
'lam    = atan2(rE, rN);'
'lamdot = (rE*vN - rN*vE) / max(R^2, 1);'
'Vc     = (rN*vN + rE*vE) / max(R, 1);        % Vc = -dR/dt'
'V      = max(sqrt(vN^2 + vE^2), 1);          % 수평 속도'
''
'% --- 유도 법칙'
'if done == 0'
'    if mode == 1'
'        psic = lam;'
'    elseif mode == 2'
'        psic = psic + Nn*Vc*lamdot/V*dt;      % a = N*Vc*lamdot, dpsi/dt = a/V'
'    else'
'        if pn_on == 0'
'            psic = lam;'
'            e = atan2(sin(lam - psi), cos(lam - psi));'
'            if abs(e) < epsw'
'                pn_on = 1; psic = psi;'
'            end'
'        else'
'            psic = psic + Nn*Vc*lamdot/V*dt;'
'        end'
'    end'
'end'
'y = [par(7); par(8); psic; k; lam; R; pn_on];'
}, newline);
end

%% ===================== 도우미 함수 =====================
function replaceWithFrom(mdl, constName, dstPort, tag)
    pos = get_param([mdl '/' constName], 'Position');
    delete_line(mdl, [constName '/1'], dstPort);
    delete_block([mdl '/' constName]);
    B([mdl '/From_' tag], 'simulink/Signal Routing/From', pos, 'GotoTag', tag);
    L(mdl, ['From_' tag '/1'], dstPort);
end

function B(path, lib, pos, varargin)
    add_block(lib, path, 'Position', pos, varargin{:});
end

function L(sys, a, b)
    add_line(sys, a, b, 'autorouting', 'on');
end
