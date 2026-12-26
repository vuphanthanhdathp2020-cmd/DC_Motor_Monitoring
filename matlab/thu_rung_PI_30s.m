function [T,K,Nhiet] = thu_rung_PI_30s(port)
% AUTO 30 s. Mo firmware CM7 tu cung goi. Moi luot can NRST/Run.
% Sau SAN SANG, dat test_request = 1 dung mot lan, khong nhan START.
% Khong dung ham demo_tinyml 10 s de doc cac tep nay.

if nargin < 1
    port = "COM4";
end

% ==========================================
% KHOI TAO UART
% ==========================================

p = serialport(port,115200,"Timeout",1);

configureTerminator(p,"LF");

flush(p);

duration_s = 30;
nPI = duration_s * 100;      % PI moi 10 ms
nI = duration_s * 10 - 1;    % Dong dien tu 0.1 den 29.9 s
A = zeros(nPI + 100,11);

N = 0;
bad = 0;
armed = false;
E = [];

clock0 = tic;

fprintf("Dang cho STM32 gui ban tin nghi...\n");

% ==========================================
% NHAN DU LIEU PI - DONG DIEN - RUNG
% ==========================================

while toc(clock0) < 120

    if p.NumBytesAvailable == 0

        pause(0.002);
        continue;

    end

    line = readline(p);

    if isempty(line) || any(ismissing(line))
        continue;
    end

    s = strtrim(char(line));

    % Ban tin ket thuc

    if startsWith(s,'END,')

        E = docSoNguyen(s(5:end),8);

        if isempty(E)
            error("Ban tin END khong hop le.");
        end

        break;

    end

    % Ban tin gia toc

    if startsWith(s,'V,')

        v = docSoNguyen(s(3:end),11);

        if isempty(v)

            bad = bad + 1;
            continue;

        end

        N = N + 1;

        if N > size(A,1)
            error("Vuot so mau du kien.");
        end

        A(N,:) = v;

        continue;

    end

    % Kiem tra ban tin nghi 19 cot

    if ~armed

        v = docSoNguyen(s,19);

        if numel(v) == 19

            if v(5) ~= 0 || v(6) ~= 0 || ...
               v(12) ~= 0 || v(18) ~= 0

                error("Hay Reset -> Run lai STM32.");

            end

            if v(2) ~= 300
                error('Muc dat nghi phai la 30 RPM. Kiem tra dung ban CM7 AUTO 30 s va NRST/Run.');
            end
            armed = true;

            fprintf("SAN SANG!\n");

            fprintf("Sang Keil dat test_request = 1 MOT LAN.\n");

        end

    end

end

if isempty(E)

    clear p

    error("Khong nhan duoc END. Kiem tra firmware va UART.");

end

% ==========================================
% NHAN DU LIEU HAI CAM BIEN DS18B20
% ==========================================

B = zeros(0,5);

infoT = [];

badT = 0;

oldTD = false;

if E(4) == 0

    fprintf("\nDang nhan du lieu hai DS18B20...\n");

    % Gui yeu cau nhiet do

    write(p,uint8('T'),"uint8");

    clockT = tic;

    while toc(clockT) < 5

        if p.NumBytesAvailable == 0

            pause(0.002);
            continue;

        end

        lineT = readline(p);

        if isempty(lineT) || any(ismissing(lineT))
            continue;
        end

        lineT = strtrim(char(lineT));

        % Ban tin hai cam bien
        % TD2,time_ms,rawMotor,rawAmbient,
        % statusMotor,statusAmbient

        if startsWith(lineT,'TD2,')

            vT = docSoNguyen(lineT(5:end),5);

            if ~isempty(vT)

                B(end+1,:) = vT;

            else

                badT = badT + 1;

            end

        % Phat hien firmware cu

        elseif startsWith(lineT,'TD,')

            oldTD = true;

        % Ket thuc truyen nhiet do

        elseif startsWith(lineT,'TE,')

            infoT = docSoNguyen(lineT(4:end),4);

            break;

        end

    end

end

clear p

% ==========================================
% KIEM TRA BAN TIN NHIET DO
% ==========================================

if oldTD

    warning('STM32 dang gui TD thay vi TD2. Kiem tra firmware.');

end

tempFrameOK = numel(infoT) == 4 && ...
              ~isempty(B) && ...
              size(B,1) == infoT(1) && ...
              infoT(2) == E(1) && ...
              infoT(3) == E(3) && ...
              infoT(4) == E(7) && ...
              all(diff(B(:,1)) > 0) && ...
              all(B(:,1) >= 0 & B(:,1) < duration_s*1000) && ...
              badT == 0 && ...
              ~oldTD;

if ~tempFrameOK

    warning('Du lieu nhiet do khong day du hoac khong hop le.');

    B = zeros(0,5);

end

% ==========================================
% CHUYEN DOI DON VI NHIET DO
% ==========================================

Time_T_s = B(:,1)/1000;

Temp_Motor_C = B(:,2)/16;

Temp_Ambient_C = B(:,3)/16;

StatusMotor = B(:,4);

StatusAmbient = B(:,5);

% Kiem tra cam bien dong co

MotorValid = StatusMotor == 0 & ...
             Temp_Motor_C >= -55 & ...
             Temp_Motor_C <= 125;

% Kiem tra cam bien moi truong

AmbientValid = StatusAmbient == 0 & ...
               Temp_Ambient_C >= -55 & ...
               Temp_Ambient_C <= 125;

% Loai bo gia tri loi

Temp_Motor_C(~MotorValid) = NaN;

Temp_Ambient_C(~AmbientValid) = NaN;

% Tinh chenh lech nhiet do

Delta_T_C = Temp_Motor_C - Temp_Ambient_C;

% Ca hai cam bien hop le

TempValid = MotorValid & AmbientValid;

% ==========================================
% TAO BANG DU LIEU NHIET DO
% ==========================================

Nhiet = table(Time_T_s,...
              Temp_Motor_C,...
              Temp_Ambient_C,...
              Delta_T_C,...
              MotorValid,...
              AmbientValid,...
              StatusMotor,...
              StatusAmbient);

disp(Nhiet);

fprintf('\n===== KET QUA HAI DS18B20 =====\n');

fprintf('So cap mau nhiet do: %d\n',...
        height(Nhiet));

fprintf('Mau dong co hop le: %d\n',...
        sum(MotorValid));

fprintf('Mau moi truong hop le: %d\n',...
        sum(AmbientValid));

fprintf('So cap mau hop le: %d\n',...
        sum(TempValid));

fprintf('Nhiet do dong co TB: %.4f C\n',...
        mean(Temp_Motor_C,'omitnan'));

fprintf('Nhiet do moi truong TB: %.4f C\n',...
        mean(Temp_Ambient_C,'omitnan'));

fprintf('Chenh lech nhiet do TB: %.4f C\n',...
        mean(Delta_T_C,'omitnan'));

fprintf('Ban tin nhiet do sai dinh dang: %d\n',...
        badT);

if height(Nhiet) > 1

    dtT = diff(Time_T_s)*1000;

    fprintf('Chu ky nhiet do TB: %.2f ms\n',...
            mean(dtT));

    fprintf('Chu ky nhiet do lon nhat: %.2f ms\n',...
            max(dtT));

end

% Kiem tra chat luong nhiet do

tempOK = tempFrameOK && ...
         height(Nhiet) == duration_s && ...
         all(TempValid) && ...
         all(abs(diff(B(:,1))-1000) <= 50);

if ~tempOK

    warning('Can kiem tra chu ky va du lieu hai DS18B20.');

end

% ==========================================
% HIEN THI KET QUA THU DU LIEU
% ==========================================

fprintf("\n===== KET QUA THU DU LIEU =====\n");

fprintf("Mau rung STM32: %d\n",E(1));

fprintf("Mau rung MATLAB: %d\n",N);

fprintf("So lan chua co mau moi: %d\n",E(2));

fprintf("So mau dong STM32: %d\n",E(3));

fprintf("pi_fault: %d\n",E(4));

fprintf("senlog_error: %d\n",E(5));

fprintf("vib_error: %d\n",E(6));

fprintf("Chu ky PI lon nhat: %d ms\n",E(7));

fprintf("Canh bao toc do: %d\n",E(8));

fprintf("Dong UART sai dinh dang: %d\n",bad);

if N == 0

    error("Khong co mau gia toc. Kiem tra ma loi phia tren.");

end

A = A(1:N,:);

% ==========================================
% CHUYEN DOI DON VI
% ==========================================

seq = A(:,1);

t_pi = A(:,2)/1000;

ref = A(:,3)/10;

rpm = A(:,4)/10;

pwm = A(:,5)/10;

t_vib = A(:,6)/1000;

X = A(:,7)*0.0039;

Y = A(:,8)*0.0039;

Z = A(:,9)*0.0039;

t_current = A(:,10)/1000;

current = A(:,11);

% Chi danh dau mau dong moi

newI = (A(:,10)>0) & ...
       [true; diff(A(:,10))~=0];

% ==========================================
% TAO BANG DU LIEU GOC 12 COT
% ==========================================

T = table(seq,t_pi,ref,rpm,pwm,t_vib,...
          X,Y,Z,t_current,current,newI,...
    'VariableNames',{...
    'STT','Time_PI_s','Ref_RPM','RPM',...
    'PWM_pct','Time_Vib_s',...
    'X_g','Y_g','Z_g',...
    'Time_I_s','Current_mA','NewCurrent'});

% ==========================================
% TAO TEN FILE CSV
% ==========================================

folder = 'D:\D_\do_an2\dulieu\Normal1';

if ~exist(folder,'dir')
    mkdir(folder);
end

stamp = char(datetime('now',...
    'Format','yyyyMMdd_HHmmss_SSS'));

base = fullfile(folder,['PI_rung_30s_' stamp]);

% Luu dong loat sau khi kiem tra 5 doan.
% ==========================================
% THEM 9 COT NHIET DO
% ==========================================

m = height(T);

T.Time_T_s = nan(m,1);

T.Temp_Motor_C = nan(m,1);

T.Temp_Ambient_C = nan(m,1);

T.Delta_T_C = nan(m,1);

T.MotorValid = false(m,1);

T.AmbientValid = false(m,1);

T.TempValid = false(m,1);

T.NewTemp = false(m,1);

T.TempAge_s = nan(m,1);

% ==========================================
% DONG BO NHIET DO THEO THOI GIAN PI
% ==========================================

for j = 1:height(Nhiet)

    t_start = Nhiet.Time_T_s(j);

    t_end = t_start + 1.5;

    if j < height(Nhiet)

        t_end = min(t_end,...
                    Nhiet.Time_T_s(j+1));

    end

    idxT = find(T.Time_PI_s >= t_start & ...
                T.Time_PI_s < t_end);

    if isempty(idxT)
        continue;
    end

    % Thoi gian do nhiet do

    T.Time_T_s(idxT) = t_start;

    % Nhiet do dong co

    T.Temp_Motor_C(idxT) = ...
        Nhiet.Temp_Motor_C(j);

    % Nhiet do moi truong

    T.Temp_Ambient_C(idxT) = ...
        Nhiet.Temp_Ambient_C(j);

    % Chenh lech nhiet do

    T.Delta_T_C(idxT) = ...
        Nhiet.Delta_T_C(j);

    % Trang thai tung cam bien

    T.MotorValid(idxT) = ...
        Nhiet.MotorValid(j);

    T.AmbientValid(idxT) = ...
        Nhiet.AmbientValid(j);

    % Ca hai cam bien hop le

    T.TempValid(idxT) = ...
        Nhiet.MotorValid(j) && ...
        Nhiet.AmbientValid(j);

    % Danh dau cap mau nhiet do moi

    T.NewTemp(idxT(1)) = true;

    % Tuoi cua du lieu nhiet do

    T.TempAge_s(idxT) = ...
        T.Time_PI_s(idxT) - t_start;

end

% Kiem tra dong bo du 30 cap mau

tempOK = tempOK && ...
         sum(T.NewTemp) == duration_s && ...
         sum(T.NewTemp & T.TempValid) == duration_s;

% ==========================================
% KIEM TRA BANG TONG HOP 21 COT
% ==========================================


fprintf('\n===== DU LIEU CSV TONG HOP =====\n');

fprintf('So dong du lieu: %d\n',height(T));

fprintf('So cot du lieu: %d\n',width(T));

fprintf('So cap mau nhiet do moi: %d\n',...
        sum(T.NewTemp));

fprintf('So cap mau nhiet do moi hop le: %d\n',...
        sum(T.NewTemp & T.TempValid));

fprintf('So dong co nhiet do hop le: %d\n',...
        sum(T.TempValid));

fprintf('So dong chua co nhiet do hop le: %d\n',...
        sum(~T.TempValid));


% ==========================================
% KIEM TRA CHAT LUONG DU LIEU
% ==========================================

seqOK = isequal(seq,(1:N).');

fprintf("So mau dong khac nhau: %d\n",...
        sum(newI));

if N > 1

    dt = diff(t_vib)*1000;

    fprintf("dt rung trung vi: %.2f ms\n",...
            median(dt));

    fprintf("dt rung lon nhat: %.2f ms\n",...
            max(dt));

end

% Kiem tra ca lich toc do, tranh tron du lieu cua firmware 10 s.
refExpected = 30*ones(N,1);
refExpected(t_pi>=6 & t_pi<24) = 60;
refExpected(t_pi>=12 & t_pi<18) = 90;
refOK = all(t_pi>=0 & t_pi<duration_s) && all(ref==refExpected);
if ~refOK
    warning('Lich toc do khong khop AUTO 30 s.');
end
runOK = armed && refOK && ...
       N == E(1) && ...
       seqOK && ...
       E(3) == nI && ...
       sum(newI) == nI && ...
       all(E(4:6)==0) && ...
       E(7)==10 && ...
       E(8)==0 && ...
       bad==0 && ...
       N+E(2)==nPI && ...
       all(diff(t_pi)>0) && ...
       all(diff(t_vib)>0) && ...
       all(diff(t_current(newI))>0) && ...
       tempOK && ...
       width(T)==21;

if ~runOK

    warning("Luot do can kiem tra truoc khi dung bao cao.");

else

    fprintf('\nKIEM TRA THU DU LIEU: DAT\n');

end

% ==========================================
% CAC KHOANG TOC DO ON DINH
% ==========================================

% Bo 2 s dau moi bac de dong co on dinh. Xet [bat dau, ket thuc).
windows = [ 2  6 30;
            8 12 60;
           14 18 90;
           20 24 60;
           26 30 30];
Doan = ["30 dau";"60 tang";"90 giua";"60 giam";"30 cuoi"];
nSeg = size(windows,1);

Nv = zeros(nSeg,1);

Ni = zeros(nSeg,1);

RPM_mean = nan(nSeg,1);

PWM_mean = nan(nSeg,1);

I_mean = nan(nSeg,1);

RMS_X = nan(nSeg,1);

RMS_Y = nan(nSeg,1);

RMS_Z = nan(nSeg,1);

RMS_tong = nan(nSeg,1);

Dat = false(nSeg,1);

% ==========================================
% TINH GIA TRI TRUNG BINH VA RMS
% ==========================================

for k = 1:nSeg

    lo = windows(k,1);

    hi = windows(k,2);

    r = windows(k,3);

    idx = t_vib>=lo & ...
          t_vib<hi & ...
          ref==r;

    idxI = newI & ...
           t_current>=lo & ...
           t_current<hi;

    Nv(k) = sum(idx);

    Ni(k) = sum(idxI);

    if Nv(k)<2
        continue;
    end

    RPM_mean(k) = mean(rpm(idx));

    PWM_mean(k) = mean(pwm(idx));

    if Ni(k)>0

        I_mean(k) = mean(current(idxI));

    end

    % Loai bo thanh phan tinh tung truc

    x = X(idx)-mean(X(idx));

    y = Y(idx)-mean(Y(idx));

    z = Z(idx)-mean(Z(idx));

    % RMS tung truc

    RMS_X(k) = sqrt(mean(x.^2));

    RMS_Y(k) = sqrt(mean(y.^2));

    RMS_Z(k) = sqrt(mean(z.^2));

    % RMS tong hop

    RMS_tong(k) = sqrt(mean(x.^2+y.^2+z.^2));

    % Dieu kien danh gia

    Dat(k) = runOK && ...
             Nv(k)>=380 && ...
             Ni(k)==40 && ...
             abs(RPM_mean(k)-r)<=5 && ...
             mean(abs(rpm(idx)-r)<=8)>=0.9;

end

% ==========================================
% BANG KET QUA ON DINH
% ==========================================

K = table(Doan,Nv,Ni,RPM_mean,PWM_mean,...
          I_mean,RMS_X,RMS_Y,RMS_Z,...
          RMS_tong,Dat);

fprintf('\n===== KET QUA CAC DOAN ON DINH =====\n');

disp(K);

% NORMAL chi chua luot DAT. Luot khong dat van giu de tim nguyen nhan.
if ~all(Dat)
    folder = fullfile(folder,'Can_kiem_tra');
    if ~exist(folder,'dir'), mkdir(folder); end
    base = fullfile(folder,['PI_rung_30s_' stamp]);
end
writetable(T(:,1:12),[base '_mau.csv']);
writetable(Nhiet,[base '_nhiet.csv']);
writetable(T,[base '_tong_hop.csv']);
writetable(K,[base '_on_dinh.csv']);

if all(Dat)

    fprintf('\nKET QUA CA 5 DOAN: DAT\n');

else

    fprintf('\nKET QUA: CO DOAN CHUA DAT\n');

end

fprintf("\nDa luu tai: %s\n",folder);

% ==========================================
% VE 6 DO THI
% ==========================================

figure('Name',...
       'AUTO 30 s - PI - Dong dien - Rung - Nhiet do',...
       'Color','w');

% ------------------------------------------
% DO THI 1: TOC DO
% ------------------------------------------

subplot(6,1,1);

stairs(t_pi,ref,'b--','LineWidth',1.2);

hold on;

plot(t_pi,rpm,'r');

ylabel('RPM');

legend('Dat','Do','Location','best');

xlim([0 duration_s]);

grid on;

% ------------------------------------------
% DO THI 2: PWM
% ------------------------------------------

subplot(6,1,2);

plot(t_pi,pwm,'b','LineWidth',1);

ylabel('PWM (%)');

xlim([0 duration_s]);

grid on;

% ------------------------------------------
% DO THI 3: DONG DIEN
% ------------------------------------------

subplot(6,1,3);

plot(t_current(newI),current(newI),'.-');

ylabel('Dong (mA)');

xlim([0 duration_s]);

grid on;

% ------------------------------------------
% DO THI 4: RUNG DONG CO
% ------------------------------------------

subplot(6,1,4);

plot(t_vib,X-mean(X));

hold on;

plot(t_vib,Y-mean(Y));

plot(t_vib,Z-mean(Z));

ylabel('Gia toc (g)');

legend('X','Y','Z','Location','best');

xlim([0 duration_s]);

grid on;

% ------------------------------------------
% DO THI 5: HAI CAM BIEN NHIET DO
% ------------------------------------------

subplot(6,1,5);

plot(Nhiet.Time_T_s,...
     Nhiet.Temp_Motor_C,...
     'r-o','LineWidth',1.3,...
     'MarkerSize',4);

hold on;

plot(Nhiet.Time_T_s,...
     Nhiet.Temp_Ambient_C,...
     'b-s','LineWidth',1.3,...
     'MarkerSize',4);

ylabel('Nhiet do (°C)');

legend('Dong co','Moi truong',...
       'Location','best');

xlim([0 duration_s]);

grid on;

% Dieu chinh truc Y nhiet do

allTemp = [Nhiet.Temp_Motor_C;
           Nhiet.Temp_Ambient_C];

allTemp = allTemp(isfinite(allTemp));

if ~isempty(allTemp)

    tmin = min(allTemp);

    tmax = max(allTemp);

    ylim([tmin-0.5 tmax+0.5]);

end

% ------------------------------------------
% DO THI 6: CHENH LECH NHIET DO
% ------------------------------------------

subplot(6,1,6);

plot(Nhiet.Time_T_s,...
     Nhiet.Delta_T_C,...
     'm-o','LineWidth',1.3,...
     'MarkerSize',4);

hold on;

yline(0,'k--');

ylabel('\Delta T (°C)');

xlabel('Thoi gian (s)');

xlim([0 duration_s]);

grid on;

% Dieu chinh truc Y Delta T

validDelta = Nhiet.Delta_T_C(...
             isfinite(Nhiet.Delta_T_C));

if ~isempty(validDelta)

    dmin = min([0; validDelta]);

    dmax = max([0; validDelta]);

    ylim([dmin-0.25 dmax+0.25]);

end

end

% ==========================================
% HAM PHU KIEM TRA BAN TIN UART
% ==========================================

function v = docSoNguyen(s,n)

v = [];

if isempty(s)
    return;
end

% Kiem tra so luong dau phay

if nnz(s == ',') ~= n-1
    return;
end

% Chi chap nhan cac truong so nguyen

if isempty(regexp(s,...
        '^\s*[+-]?\d+(\s*,\s*[+-]?\d+)*\s*$',...
        'once'))

    return;

end

% Chuyen chuoi thanh day so

v = sscanf(strrep(s,',',' '),'%f').';

if numel(v) ~= n || any(~isfinite(v))

    v = [];

end

end