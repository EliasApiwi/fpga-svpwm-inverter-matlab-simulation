%% =======================================================================
%  foc_current_controller.m  --  Field-oriented control of a surface PMSM
%  -----------------------------------------------------------------------
%  Cascade structure, as implemented by the FPGA/SoC control path:
%
%    speed ref --> [ speed PI ] --> iq*        id* = 0  (MTPA for Ld = Lq)
%                       |                          |
%                       v                          v
%                  [ id PI ] [ iq PI ] --> decoupling --> [ inverse Park ]
%                       |                          |
%                       +------> vd, vq ----------> [ SVPWM ] -> inverter
%                                                          |
%                        <---- Clarke / Park <---- id, iq <-+
%
%  The machine is a surface-mount PMSM (Ld = Lq), so the maximum-torque-
%  per-ampere locus coincides with id = 0.  For an interior PM (Ld < Lq) the
%  MTPA locus moves to negative id and the id* formula changes; this is
%  stated in the README rather than hidden here.
%
%  Compatibility: MATLAB R2024b and GNU Octave 8+ (verified on Octave 11.1).
%
%  Run from the repository root:
%      octave --no-gui matlab/foc_current_controller.m
%  Produces assets/data/foc_step_response.csv and a console report with the
%  step-response metrics (rise time, load-drop dip, recovery time).
% =======================================================================

clear; close all; clc;

%% ------------------------- 1. Machine data -------------------------------
Rs    = 0.45;          % stator resistance                          [Ohm]
Ld    = 1.6e-3;        % d-axis inductance                          [H]
Lq    = 1.6e-3;        % q-axis inductance (surface PM: Ld = Lq)    [H]
psi_f = 0.0855;        % permanent-magnet flux linkage              [Wb]
pp    = 2;             % pole pairs
J     = 8.0e-4;        % rotor inertia                              [kg m^2]
Bv    = 2.0e-4;        % viscous friction                           [N m s]

Vdc   = 400;           % DC bus voltage                             [V]
Vmax  = Vdc/sqrt(3);   % linear SVPWM voltage limit (phase peak)    [V]
imax  = 8;             % current limit                              [A]

%% ------------------------ 2. Time base -----------------------------------
Tc    = 100e-6;        % current-loop period, 10 kHz                [s]
h     = 2e-6;          % plant integration step, 50 per Tc          [s]
SUB   = round(Tc/h);
t_end = 0.20;          % simulated time                             [s]
Nc    = round(t_end/Tc);

w_ref = 3000*2*pi/60;  % speed reference, 3000 rpm                  [rad/s]
TL    = zeros(Nc+1,1);
TL_step = 0.5;                    % load torque step magnitude  [N m]
TL(round(t_end*0.4/Tc)+1:end) = TL_step;   % step at t = 80 ms

%% ---------------------- 3. Controller tuning -----------------------------
Kt = 1.5*pp*psi_f;                 % torque constant, Te = Kt*iq  [N m/A]

w_cw  = 80;                        % speed loop bandwidth         [rad/s]
Kp_w  = J*w_cw;                    % speed PI proportional gain
Ki_w  = Kp_w*w_cw/3;               % integral zero at w_cw/3 (damped step)

w_cc  = 2*pi*500;                  % current loop bandwidth       [rad/s]
Kp_d  = Ld*w_cc;                   % d-axis proportional gain     [V/A]
Ki_d  = Rs*w_cc;                   % d-axis integral gain         [V/(A s)]
Kp_q  = Lq*w_cc;
Ki_q  = Rs*w_cc;

fprintf('\n=== FOC current regulator ===\n');
fprintf('PMSM: Rs %.2f Ohm, Ld %.2f mH, Lq %.2f mH, psi %.4f Wb, %d pole pairs\n', ...
        Rs, Ld*1e3, Lq*1e3, psi_f, pp);
fprintf('Kt %.4f N m/A | speed PI Kp %.4g Ki %.4g | current PI Kp %.3f Ki %.1f\n', ...
        Kt, Kp_w, Ki_w, Kp_d, Ki_d);
fprintf('Current loop bandwidth %.0f Hz, speed loop %.0f Hz\n', w_cc/2/pi, w_cw/2/pi);

%% ------------------------- 4. State and log ------------------------------
id = 0; iq = 0; wm = w_ref; th_e = 0;     % plant states (start at speed)
int_w = 0; int_d = 0; int_q = 0;          % PI integrators

log = zeros(Nc+1, 10);
cnt = 0;

for k = 0:Nc
    we = pp*wm;                            % electrical speed      [rad/s]

    % ---------------- speed loop (outer, same rate as current) -----------
    e_w   = w_ref - wm;
    int_w = int_w + e_w*Tc;
    T_ref = Kp_w*e_w + Ki_w*int_w;
    iq_ref = max(min(T_ref/Kt, imax), -imax);
    % anti-windup: hold the integrator when the torque command saturates
    if abs(T_ref/Kt) > imax
        int_w = int_w - e_w*Tc;
    end
    id_ref = 0;                            % MTPA for Ld = Lq

    % ---------------- current loops (inner) ------------------------------
    e_d = id_ref - id;
    e_q = iq_ref - iq;
    int_d = int_d + e_d*Tc;
    int_q = int_q + e_q*Tc;

    vd_pi = Kp_d*e_d + Ki_d*int_d;
    vq_pi = Kp_q*e_q + Ki_q*int_q;

    % cross-coupling feed-forward and back-EMF feed-forward
    vd = vd_pi - we*Lq*iq;
    vq = vq_pi + we*(Ld*id + psi_f);

    % circular voltage limit with back-calculation anti-windup
    vmag = hypot(vd, vq);
    if vmag > Vmax
        sc = Vmax/vmag;
        vd = vd*sc;
        vq = vq*sc;
        int_d = int_d - e_d*Tc;
        int_q = int_q - e_q*Tc;
    end

    Te = 1.5*pp*(psi_f*iq + (Ld-Lq)*id*iq);
    cnt = cnt + 1;
    log(cnt,:) = [k*Tc, wm*60/2/pi, w_ref*60/2/pi, iq_ref, iq, id, Te, TL(k+1), vq, we];

    % ---------------- plant integration (SUB substeps) -------------------
    for s = 1:SUB
        we  = pp*wm;
        did = (vd - Rs*id + we*Lq*iq)/Ld;
        diq = (vq - Rs*iq - we*(Ld*id + psi_f))/Lq;
        dwe = pp*(Te - TL(k+1) - Bv*wm)/J;      % mechanical equation in N m
        id = id + h*did;
        iq = iq + h*diq;
        wm = wm + h*dwe/pp;                     % back to mechanical speed
        th_e = th_e + h*we;
        Te = 1.5*pp*(psi_f*iq + (Ld-Lq)*id*iq);
    end
end

log = log(1:cnt,:);

%% --------------------------- 5. Metrics ----------------------------------
t      = log(:,1);
wm_rpm = log(:,2);
wrpm   = log(:,3);
iq_m   = log(:,5);
id_m   = log(:,6);

% Regulation before the disturbance
istep   = find(TL(1:cnt) >= TL_step, 1);
w_pre   = mean(wm_rpm(istep-100:istep-1));          % 10 ms mean before the step
i0     = find(t >= 0.01, 1);
err_pre = max(abs(wm_rpm(i0:istep-1) - wrpm(i0:istep-1)));

% Load step: dip, then the first return to +-1 % of the pre-step speed
[w_dip, imin] = min(wm_rpm(istep:end));
imin  = istep + imin - 1;
after = find(abs(wm_rpm(imin:end) - w_pre) < 0.01*w_pre, 1);
if isempty(after); t_rec = NaN; else; t_rec = t(imin+after-1) - t(istep); end

% Steady-state q-axis current should equal (load torque + friction)/Kt
iq_exp = (TL_step + Bv*w_ref)/Kt;
iq_ss  = mean(iq_m(end-200:end));
w_ss  = mean(wm_rpm(end-200:end));

fprintf('\nRegulation error before the step : %.2f rpm over %4.0f ms\n', ...
        err_pre, t(istep-1)*1e3);
fprintf('Speed at the load step           : %7.1f rpm\n', w_pre);
fprintf('Speed dip after the step         : %6.1f rpm (%.1f %%)\n', ...
        w_pre - w_dip, (w_pre-w_dip)/w_pre*100);
fprintf('Recovery to +-1 %% of pre-step speed: %.1f ms\n', t_rec*1e3);
fprintf('id during the run                : max |id| = %.4f A (MTPA check)\n', max(abs(id_m)));
fprintf('iq steady state                  : %.3f A (expected (TL+B*w)/Kt = %.3f A)\n', ...
        iq_ss, iq_exp);
fprintf('iq peak                          : %.2f A\n', max(abs(iq_m)));
fprintf('Speed after recovery             : %.1f rpm\n', w_ss);

assert(max(abs(id_m)) < 0.25, 'id does not stay on the MTPA locus');
assert(abs(w_ss - w_ref*60/2/pi) < 0.01*w_ref*60/2/pi, ...
       'speed does not return to the reference after the load step');
assert(abs(iq_ss - iq_exp) < 0.1*iq_exp, ...
       'steady-state iq does not match the load torque');

%% --------------------------- 6. Export -----------------------------------
thisdir = fileparts(mfilename('fullpath'));
if isempty(thisdir); thisdir = pwd; end
outdir = fullfile(thisdir, '..', 'assets', 'data');
if ~exist(outdir, 'dir'); mkdir(outdir); end

fid = fopen(fullfile(outdir,'foc_step_response.csv'),'w');
fprintf(fid, 't_ms,speed_rpm,speed_ref_rpm,iq_ref,iq,id,Te,TL,vq,we\n');
Log = log;
Log(:,1) = Log(:,1)*1e3;            % the file is in milliseconds
fprintf(fid, '%.5f,%.3f,%.1f,%.4f,%.4f,%.4f,%.5f,%.4f,%.3f,%.2f\n', Log.');
fclose(fid);

fid = fopen(fullfile(outdir,'foc_summary.txt'),'w');
fprintf(fid, 'regulation_err_rpm %.3f\n', err_pre);
fprintf(fid, 'speed_dip_rpm %.3f\n', w_pre-w_dip);
fprintf(fid, 'recovery_ms %.3f\n', t_rec*1e3);
fprintf(fid, 'max_abs_id_A %.5f\n', max(abs(id_m)));
fprintf(fid, 'peak_iq_A %.3f\n', max(abs(iq_m)));
fprintf(fid, 'iq_ss_A %.4f\n', iq_ss);
fprintf(fid, 'iq_expected_A %.4f\n', iq_exp);
fprintf(fid, 'final_speed_rpm %.2f\n', wm_rpm(end));
fclose(fid);

fprintf('\nwrote %s\n', fullfile(outdir,'foc_step_response.csv'));
fprintf('wrote %s\n', fullfile(outdir,'foc_summary.txt'));
