function [T,K,Nhiet] = thu_rung_PI(port)

if nargin < 1
    port = "COM4";
end

p = serialport(port,115200,"Timeout",1);
configureTerminator(p,"LF");
flush(p);

A = zeros(1100,11);

N = 0;
bad = 0;
armed = false;
E = [];

clock0 = tic;

fprintf("Dang cho STM32 gui ban tin nghi...\n");

while toc(clock0) < 75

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

        E = sscanf(strrep(s(5:end),',',' '),'%d').';

        if numel(E) ~= 8
            error("Ban tin END khong hop le.");
        end

        break;
    end

    % Ban tin gia toc
    if startsWith(s,'V,')

        v = sscanf(strrep(s(3:end),',',' '),'%d').';

        if numel(v) ~= 11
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

        v = sscanf(strrep(s,',',' '),'%d').';

        if numel(v) == 19

            if v(5) ~= 0 || v(6) ~= 0 || ...
               v(12) ~= 0 || v(18) ~= 0

                error("Hay Reset -> Run lai STM32.");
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
% NHAN DU LIEU NHIET DO DS18B20
% ==========================================

B = zeros(0,3);

infoT = [];

if E(4) == 0

    fprintf("\nDang nhan nhiet do DS18B20...\n");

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

        lineT = strtrim(lineT);

        % Du lieu nhiet do

        if startsWith(lineT,"TD,")

            vT = sscanf(char(lineT), ...
                'TD,%f,%f,%f');

            if numel(vT) == 3

                B(end+1,:) = vT.';

            end

        % Ket thuc truyen nhiet do

        elseif startsWith(lineT,"TE,")

            infoT = sscanf(char(lineT), ...
                'TE,%f,%f,%f,%f');

            break;

        end

    end

end

clear p

% Kiem tra du lieu nhiet do

tempFrameOK = numel(infoT) == 4 && ...
              ~isempty(B) && ...
              size(B,1) == infoT(1) && ...
              infoT(2) == E(1) && ...
              infoT(3) == E(3) && ...
              all(diff(B(:,1)) > 0) && ...
              all(B(:,1) >= 0 & B(:,1) < 10000);

if ~tempFrameOK

    warning('Du lieu nhiet do khong day du.');

    B = zeros(0,3);

end

% Chuyen doi don vi

Time_T_s = B(:,1)/1000;

Temp_C = B(:,2)/16;

Status = B(:,3);

TempValid = Status == 0 & ...
            Temp_C >= -55 & Temp_C <= 125;

Temp_C(~TempValid) = NaN;

% Tao bang nhiet do

Nhiet = table(Time_T_s,Temp_C,TempValid,Status);

disp(Nhiet);

fprintf('\n===== KET QUA NHIET DO =====\n');

fprintf('So mau nhiet do: %d\n',height(Nhiet));

fprintf('So mau hop le: %d\n',sum(TempValid));

fprintf('Nhiet do trung binh: %.3f C\n', ...
    mean(Temp_C,'omitnan'));

tempOK = tempFrameOK && ...
         height(Nhiet) == 10 && ...
         all(TempValid) && ...
         all(abs(diff(Time_T_s)-1) <= 0.05);

if ~tempOK

    warning('Can kiem tra chu ky va du lieu nhiet do.');

end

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

% Chuyen doi don vi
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

% Bang du lieu
T = table(seq,t_pi,ref,rpm,pwm,t_vib,...
          X,Y,Z,t_current,current,newI,...
    'VariableNames',{...
    'STT','Time_PI_s','Ref_RPM','RPM',...
    'PWM_pct','Time_Vib_s',...
    'X_g','Y_g','Z_g',...
    'Time_I_s','Current_mA','NewCurrent'});

% Luu CSV
folder = fileparts(mfilename('fullpath'));

stamp = char(datetime('now',...
    'Format','yyyyMMdd_HHmmss_SSS'));

base = fullfile(folder,['PI_rung_' stamp]);

writetable(T,[base '_mau.csv']);
% Luu rieng du lieu nhiet do

if ~isempty(Nhiet)

    writetable(Nhiet,[base '_nhiet.csv']);

end

m = height(T);

T.Time_T_s = nan(m,1);
T.Temp_C = nan(m,1);
T.TempValid = false(m,1);
T.NewTemp = false(m,1);
T.TempAge_s = nan(m,1);

% Dong bo theo thoi gian

for j = 1:height(Nhiet)

    t_start = Nhiet.Time_T_s(j);

    t_end = t_start + 1.5;

    if j < height(Nhiet)

        t_end = min(t_end,Nhiet.Time_T_s(j+1));

    end

    idxT = find(T.Time_PI_s >= t_start & ...
                T.Time_PI_s < t_end);

    if isempty(idxT)
        continue;
    end

    T.Time_T_s(idxT) = t_start;

    if Nhiet.TempValid(j)

        T.Temp_C(idxT) = Nhiet.Temp_C(j);

        T.TempValid(idxT) = true;

        T.NewTemp(idxT(1)) = true;

        T.TempAge_s(idxT) = ...
            T.Time_PI_s(idxT) - t_start;

    end

end

% Luu file CSV tong hop

writetable(T,[base '_tong_hop.csv']);

fprintf('So dong du lieu: %d\n',height(T));

fprintf('So cot du lieu: %d\n',width(T));

fprintf('So mau nhiet do moi: %d\n',sum(T.NewTemp));

fprintf('So dong co nhiet do hop le: %d\n',sum(T.TempValid));

fprintf('Da luu file: %s\n',[base '_tong_hop.csv']);
% Kiem tra du lieu
seqOK = isequal(seq,(1:N).');

fprintf("So mau dong khac nhau: %d\n",sum(newI));

if N > 1

    dt = diff(t_vib)*1000;

    fprintf("dt rung trung vi: %.2f ms\n",median(dt));
    fprintf("dt rung lon nhat: %.2f ms\n",max(dt));

end

runOK = armed && ...
       N == E(1) && seqOK && ...
       E(3) == 99 && sum(newI) == 99 && ...
       all(E(4:6)==0) && E(7)==10 && ...
       E(8)==0 && bad==0 && ...
       N+E(2)==1000 && ...
       all(diff(t_pi)>0) && ...
       all(diff(t_vib)>0) && ...
       tempOK;

if ~runOK
    warning("Luot do can kiem tra truoc khi dung bao cao.");
end

% Cac khoang toc do on dinh
windows = [1.5 3.0 60;
           4.5 6.0 90;
           7.5 9.0 60];

Doan = ["60 dau";"90 giua";"60 cuoi"];

Nv = zeros(3,1);
Ni = zeros(3,1);

RPM_mean = nan(3,1);
PWM_mean = nan(3,1);
I_mean = nan(3,1);

RMS_X = nan(3,1);
RMS_Y = nan(3,1);
RMS_Z = nan(3,1);
RMS_tong = nan(3,1);

Dat = false(3,1);

for k = 1:3

    lo = windows(k,1);
    hi = windows(k,2);
    r = windows(k,3);

    idx = t_vib>=lo & t_vib<hi & ref==r;

    idxI = newI & t_current>=lo & t_current<hi;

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

    RMS_X(k) = sqrt(mean(x.^2));
    RMS_Y(k) = sqrt(mean(y.^2));
    RMS_Z(k) = sqrt(mean(z.^2));

    RMS_tong(k) = sqrt(mean(x.^2+y.^2+z.^2));

    Dat(k) = runOK && ...
             Nv(k)>=140 && Ni(k)==15 && ...
             abs(RPM_mean(k)-r)<=5 && ...
             mean(abs(rpm(idx)-r)<=8)>=0.9;

end

K = table(Doan,Nv,Ni,RPM_mean,PWM_mean,...
          I_mean,RMS_X,RMS_Y,RMS_Z,RMS_tong,Dat);

disp(K);

writetable(K,[base '_on_dinh.csv']);

fprintf("\nDa luu tai: %s\n",folder);

% Ve do thi
figure('Name','PI - Dong dien - Rung dong co');

subplot(5,1,1);

stairs(t_pi,ref,'b--','LineWidth',1.2);
hold on;
plot(t_pi,rpm,'r');

ylabel('RPM');
legend('Dat','Do');
grid on;

subplot(5,1,2);

plot(t_pi,pwm,'b');
ylabel('PWM (%)');
grid on;

subplot(5,1,3);

plot(t_current(newI),current(newI),'.-');
ylabel('Dong (mA)');
grid on;

subplot(5,1,4);

plot(t_vib,X-mean(X));
hold on;
plot(t_vib,Y-mean(Y));
plot(t_vib,Z-mean(Z));

ylabel('Gia toc (g)');
legend('X','Y','Z');
grid on;

% Do thi nhiet do

subplot(5,1,5);

plot(Nhiet.Time_T_s,Nhiet.Temp_C, ...
    'r-o','LineWidth',1.3,...
    'MarkerSize',4);

ylabel('Nhiet do (°C)');

xlabel('Thoi gian (s)');

xlim([0 10]);

grid on;

if any(Nhiet.TempValid)

    tmin = min(Nhiet.Temp_C,[],'omitnan');
    tmax = max(Nhiet.Temp_C,[],'omitnan');

    ylim([tmin-0.5 tmax+0.5]);

end

end