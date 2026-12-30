function [K, P] = CHAY_TINYML_V4(arg)
% THU NGHIEM NGOAI TUYEN - KHONG DOC COM, KHONG DIEU KHIEN DONG CO.
% K = CHAY_TINYML_V4;       doc 104 CSV, tinh lai dac trung va kiem tra cheo
% CHAY_TINYML_V4('xem')     xem ket qua da luu
% CHAY_TINYML_V4('thu8')    doi chieu 8 luot bo sung, chi dung phan 60 RPM
% CHAY_TINYML_V4('thu')     chon CSV mau theo dung 12 cot cua thu_rung_PI_30s
% [K,P] = CHAY_TINYML_V4(T) bang T, hoac duong dan file CSV
% Ket qua suy luan tung cua so dung mo hinh thu nghiem 3 moc. Khong dung
% du lieu da hoc de danh gia do chinh xac. Khong xuat C hoac sua V3.
root=fileparts(mfilename('fullpath'));
out=fullfile(root,'ket_qua_V4');
file=fullfile(out,'V4_offline.mat');
P=[];
if nargin==1
    txt=ischar(arg)||isa(arg,'string');
    if ~exist(file,'file'),error('Can chay K = CHAY_TINYML_V4; truoc.');end
    z=load(file,'model','endpoints','K');
    if ~isfield(z,'model')||~isfield(z.model,'version')||z.model.version~=4
        error('Sai mo hinh thu nghiem V4.');
    end
    if txt && strcmpi(char(arg),'xem')
        K=z.K; v4_show(K); v4_graph(K); return
    elseif txt && strcmpi(char(arg),'thu8')
        K=v4_eight(root,z.endpoints,z.model,out); return
    elseif txt && strcmpi(char(arg),'thu')
        [fn,folder]=uigetfile({'*.csv','CSV'},'Chon tep *_mau.csv');
        if isequal(fn,0), K=[];return;end
        arg=fullfile(folder,fn);
    end
    a=v4_read(arg);
    [K,P]=v4_predict_record(a,z.model); return
end
fprintf('\nV4 THU NGHIEM | CHI PHAN TICH CSV | KHONG KET NOI STM32\n');
fprintf('Dang doc 104 tep goc, tach theo luot nhu V3...\n');
[names,fr,yr]=v4_list(fullfile(root,'luot.csv'),104);
if ~isequal([sum(yr==1);sum(yr==2);sum(yr==3);sum(yr==4)],[33;30;36;5]) || ~all(ismember(fr,1:5))
    error('Can dung bo 104 luot va 5 phan goc.');
end
[X,ref,st]=v4_data(fullfile(root,'data'),names);
id=kron((1:104)',ones(10,1)); y=yr(id); fold=fr(id);
if sum(ref==60)~=416 || size(X,1)~=1040,error('Sai so cua so.');end
q=find(ref==60); p2=zeros(size(X,1),4); p3=p2;
done=false(size(ref)); counts=zeros(5,5);
for k=1:5
    test=fold==k & ref==60;
    tr3=fold~=k;
    tr2=tr3 & ref~=60;
    if any(ismember(id(test),id(tr3))) || any(ref(tr2)==60) || ...
          any(done(test)) || sum(yr==4 & fr==k)~=1 || ...
          ~isequal(unique(ref(tr2)),[30;90])
        error('Loi tach du lieu o phan %d.',k);
    end
    fprintf('Phan %d/5: %d luot hoc, %d luot kiem tra, %d cua so 60 RPM.\n',...
        k,sum(fr~=k),sum(fr==k),sum(test));
    m2=v4_train(X(tr2,:),ref(tr2),y(tr2));
    m3=v4_train(X(tr3,:),ref(tr3),y(tr3));
    p2(test,:)=v4_predict(m2,X(test,:),ref(test));
    p3(test,:)=v4_predict(m3,X(test,:),ref(test));
    done(test)=true;
    counts(k,:)=[k sum(fr~=k) sum(fr==k) sum(tr2) sum(test)];
end
v4_require(isequal(done,ref==60));
p2=p2(q,:);p3=p3(q,:);y=y(q);id=id(q);st=st(q);
v4_require(isequal(st,repmat([8;10;20;22],104,1)));
v4_require(isequal(id,kron((1:104)',ones(4,1))));
K=v4_compare(p2,p3,yr,names);
K.folds=counts;
K.labels={'Normal','Load','Imbalance','Stall'};
K.test_rpm=60;
K.window_starts_s=[8 10 20 22];
% Luu du doan ngoai mau truoc khi hoc lai tren toan bo cac luot.
if ~exist(out,'dir'),mkdir(out);end
v4_csv(fullfile(out,'cua_so_60.csv'),names(id),fr(id),st,y,p2,p3);
v4_csv(fullfile(out,'luot_60.csv'),names,fr,-ones(104,1),yr,K.hai_moc.luot.P,K.ba_moc.luot.P);
v4_folds(fullfile(out,'tach_luot.csv'),counts);
fprintf('Dang tao hai mo hinh ngoai tuyen de thu tren du lieu khac...\n');
allY=yr(kron((1:104)',ones(10,1)));
endpoints=v4_train(X(ref~=60,:),ref(ref~=60),allY(ref~=60));
model=v4_train(X,ref,allY);
if exist('OCTAVE_VERSION','builtin'),save('-mat',file,'model','endpoints','K');
else,save(file,'model','endpoints','K','-v7');end
v4_show(K);fprintf('Thu muc ket qua: %s\n',out);
v4_graph(K);
end

function [names,fold,y]=v4_list(file,g)
f=fopen(file,'rt'); if f<0,error('Khong thay danh sach %s',file);end
c=onCleanup(@()fclose(f));
h=fgetl(f); if ~strcmp(strtrim(h),'file,fold,label'), error('Sai tieu de danh sach.');end
a=textscan(f,'%s%f%s','Delimiter',',');
names=a{1};fold=a{2};[ok,y]=ismember(a{3},{'Normal','Load','Imbalance','Stall'});
if numel(names)~=g || numel(unique(names))~=g || ~all(ok) || numel(y)~=g || numel(fold)~=g
    error('Sai danh sach, tep trung hoac nhan la.');
end
for i=1:g
    if isempty(regexp(names{i},'^PI_rung_30s_[0-9]{8}_[0-9]{6}_[0-9]{3}_mau[.]csv$','once'))
        error('Sai ten tep o hang %d',i);
    end
end
end

function [X,ref,st]=v4_data(folder,names)
g=numel(names);
st=repmat([2;4;8;10;14;16;20;22;26;28],g,1);
ref=repmat([30;30;60;60;90;90;60;60;30;30],g,1);
X=zeros(g*10,10);
for i=1:g
    try
        a=v4_read(fullfile(folder,names{i}));
        if size(a,1)<2700 || a(end,2)<29.95 || a(end,2)>30.05
            error('Thieu du lieu AUTO 30 giay.');
        end
        for k=(i-1)*10+(1:10)
            b=a(a(:,2)>=st(k)&a(:,2)<st(k)+2,:);
            X(k,:)=v4_one(b,ref(k),st(k));
        end
    catch err
        error('Loi tep %s. %s',names{i},err.message);
    end
end
end

function a=v4_read(s)
names={'STT','Time_PI_s','Ref_RPM','RPM','PWM_pct','Time_Vib_s',...
       'X_g','Y_g','Z_g','Time_I_s','Current_mA','NewCurrent'};
if ischar(s)||isa(s,'string')
    s=char(s);
    f=fopen(s,'rt');if f<0,error('Khong doc duoc %s',s);end
    line=fgetl(f);fclose(f);
    if ~ischar(line),error('CSV rong.');end
    h=strsplit(strtrim(line),',');
    if numel(h)<12 || ~isequal(h(1:12),names)
        error('Can CSV mau dung ten va thu tu 12 cot nhu bo AUTO goc.');
    end
    if exist('OCTAVE_VERSION','builtin')
        a=dlmread(s,',',1,0);
    else
        a=readmatrix(s,'NumHeaderLines',1,'Delimiter',',');
    end
    if size(a,2)<12,error('File khong du 12 cot.');end
    a=a(:,1:12);
elseif isa(s,'table')
    if ~all(ismember(names,s.Properties.VariableNames)),error('Can bang T dung ten cot AUTO.');end
    a=zeros(height(s),12);
    for j=1:12,a(:,j)=double(s.(names{j}));end
else
    error('Can bang T hoac duong dan CSV.');
end
if isempty(a)||any(~isfinite(a(:)))||any(diff(a(:,1))~=1)||any(diff(a(:,2))<=0)||...
   any(diff(a(:,6))<=0)||a(1,2)<0||a(1,2)>.05||any(~ismember(a(:,12),[0 1]))||...
   any(diff(a(a(:,12)==1,10))<=0)
    error('Kiem tra so thu tu, thoi gian va co mau dong moi.');
end
end

function x=v4_one(b,r,s)
n=size(b,1);fresh=b(:,12)==1;
if n<180 || n>210 || any(b(:,3)~=r) || sum(fresh)<18 || sum(fresh)>22 || ...
   any(diff(b(:,6))>.050001) || any(diff(b(:,2))>.050001) || b(1,2)>s+.050001 || ...
   b(end,2)<s+1.949999 || all(b(fresh,11)==0) || any(b(:,5)<0|b(:,5)>40.1)
    error('Mau thieu, SET thay doi, dong hoac PWM bat thuong tai %.3f s.',s);
end
xyz=bsxfun(@minus,b(:,7:9),mean(b(:,7:9),1));v=mean(xyz.^2,1);
q=bsxfun(@minus,b(:,4:5),mean(b(:,4:5),1));
theta=2*pi*(r/60)*(b(:,2)-s);
h=[cos(theta) sin(theta)]'*q;
h2=[cos(2*theta) sin(2*theta)]'*q;
x=[sqrt(sum(v)),sqrt(v(3)),sqrt(mean(q(:,2).^2)),mean(abs(b(fresh,11))),...
  sqrt(2*sum(h.^2,1))/n,sqrt(2*sum(h2.^2,1))/n,mean(b(:,4))/r,mean(b(:,5))];
if abs(mean(b(:,4))-r)>5 && (abs(x(9))>.25 || x(4)<60 || x(10)<30)
    error('Ngoai mien toc do va dong da hoc tai %.3f s.',s);
end
end

function m=v4_train(X,r,y)
m.version=4;m.rpm=unique(r(:))';m.log_eps=1e-5;
m.labels={'Normal','Load','Imbalance','Stall'};
m.features={'RMS_g','RMS_Z_g','PWM_std_pct','I_abs_mA','RPM_1x','PWM_1x_pct',...
    'RPM_2x','PWM_2x_pct','RPM_ratio','PWM_mean_pct'};
m.window_s=2;m.settle_s=2;m.training_windows=size(X,1);
i=y<4;
[m.mu,m.sigma,m.W]=v4_fit(log(X(i,1:8)+m.log_eps),r(i),y(i),3,m.rpm);
[m.smu,m.ssigma,m.SW]=v4_fit([log(X(:,4)+m.log_eps) X(:,9:10)],r,1+double(y==4),2,m.rpm);
end

function [mu,sd,W]=v4_fit(X,r,y,c,levels)
% Same fixed optimizer, class weights and L2 penalty as V3.
n=size(X,2); Z=zeros(size(X)); mu=zeros(numel(levels),n);sd=mu;
for k=1:numel(levels)
    id=r==levels(k);
    if ~any(id),error('Thieu moc du lieu hoc.');end
    mu(k,:)=mean(X(id,:),1);
    a=bsxfun(@minus,X(id,:),mu(k,:));
    sd(k,:)=sqrt(mean(a.^2,1));
    if any(sd(k,:)<1e-9),error('Dac trung khong co bien thien.');end
    Z(id,:)=bsxfun(@rdivide,a,sd(k,:));
end
Z=[Z ones(size(Z,1),1)];
I=eye(c);Y=I(y,:);
if any(sum(Y,1)==0),error('Thieu lop.');end
weights=Y*(1./(c*sum(Y,1)))';
W=zeros(n+1,c);
for it=1:700
    grad=Z'*bsxfun(@times,v4_softmax(Z*W)-Y,weights);
    grad(1:n,:)=grad(1:n,:)+.008*W(1:n,:);
    W=W-.18*grad;
end
end

function p=v4_softmax(x)
a=exp(bsxfun(@minus,x,max(x,[],2)));p=bsxfun(@rdivide,a,sum(a,2));
end

function P=v4_predict(m,X,r)
% Linear interpolation in the feature space used by V3. No extrapolation.
r=r(:);
if size(X,1)~=numel(r)||any(~isfinite(r))||any(r<m.rpm(1)|r>m.rpm(end))
    error('Chi noi suy SET trong mien 30 den 90 RPM.');
end
A=log(X(:,1:8)+m.log_eps);
B=[log(X(:,4)+m.log_eps) X(:,9:10)];
for level=unique(r)'
    k=find(m.rpm<=level,1,'last');
    hi=min(k+1,numel(m.rpm));
    t=0;
    if hi~=k,t=(level-m.rpm(k))/(m.rpm(hi)-m.rpm(k));end
    mu=(1-t)*m.mu(k,:)+t*m.mu(hi,:);sd=(1-t)*m.sigma(k,:)+t*m.sigma(hi,:);
    sm=(1-t)*m.smu(k,:)+t*m.smu(hi,:);ss=(1-t)*m.ssigma(k,:)+t*m.ssigma(hi,:);
    ix=r==level;
    A(ix,:)=bsxfun(@rdivide,bsxfun(@minus,A(ix,:),mu),sd);
    B(ix,:)=bsxfun(@rdivide,bsxfun(@minus,B(ix,:),sm),ss);
end
bias=ones(size(X,1),1);
run=v4_softmax([A bias]*m.W);gate=v4_softmax([B bias]*m.SW);
P=[bsxfun(@times,run,gate(:,1)) gate(:,2)];
v4_require(all(isfinite(P(:)))&&all(abs(sum(P,2)-1)<1e-8));
end

function K=v4_compare(p2,p3,yr,names)
K.hai_moc=v4_metrics(p2,yr);K.ba_moc=v4_metrics(p3,yr);
K.tep=names;K.thuc_te=yr;
end

function z=v4_metrics(P,y)
% A run metric uses just the four 60 RPM windows, never all ten.
z.cua_so=v4_score(P,kron(y,ones(4,1)));
z.bac=v4_score((P(1:2:end,:)+P(2:2:end,:))*.5,kron(y,ones(2,1)));
z.luot=v4_score((P(1:4:end,:)+P(2:4:end,:)+P(3:4:end,:)+P(4:4:end,:))*.25,y);
end

function s=v4_score(P,y)
[score,pred]=max(P,[],2);
cm=zeros(4);for j=1:numel(y),cm(y(j),pred(j))=cm(y(j),pred(j))+1;end
s.P=P;s.pred=pred;s.cm=cm;s.dung=sum(y==pred);s.tong=numel(y);
s.dung_60=sum(y==pred & score>=.60);s.sai_60=sum(y~=pred & score>=.60);s.chua_ro=sum(score<.60);
end

function v4_show(K)
fprintf('\nTHU RIENG TAI 60 RPM | 5 phan, tach theo luot do\n');
fprintf('Cua so 8-10, 10-12, 20-22, 22-24 giay. Chon lop co diem cao nhat.\n');
for j=1:2
    if j==1
        z=K.hai_moc;fprintf('\nA. Hoc 30 va 90, noi suy he so tai 60 RPM\n');
    else
        z=K.ba_moc;fprintf('\nB. Doi chieu V3, hoc 30, 60 va 90 tren cac luot khac\n');
    end
    v4_line('Cua so 2 s',z.cua_so);
    v4_line('Tung bac 60, gom 2 cua so',z.bac);
    v4_line('Moi luot, gom 4 cua so 60',z.luot);
    fprintf('Ma tran theo luot. Hang thuc te, cot du doan. Normal, Load, Imbalance, Stall.\n');
    disp(z.luot.cm);
    fprintf('Neu ap nguong hien thi 60%% cho diem trung binh: dung %d, sai %d, chua ro %d.\n',...
        z.luot.dung_60,z.luot.sai_60,z.luot.chua_ro);
    for i=find(z.luot.pred~=K.thuc_te)'
        fprintf('  %s  %s -> %s\n',K.tep{i},K.labels{K.thuc_te(i)},K.labels{z.luot.pred(i)});
    end
end
fprintf('\nDu lieu 60 RPM dung de thu noi suy. Chua kiem chung 45, 75 hay toan dai.\n');
fprintf('Khong ngoai suy 20-29 RPM. Khong thay doi V3 hay bao ve dong co.\n');
end

function v4_line(name,s)
fprintf('  %-27s %3d/%3d (%.2f%%)\n',name,s.dung,s.tong,100*s.dung/s.tong);
end

function v4_csv(file,names,fold,st,y,p2,p3)
cl={'Normal','Load','Imbalance','Stall'};
f=fopen(file,'wt');if f<0,error('Dong CSV trong Excel va thu lai.');end
c=onCleanup(@()fclose(f));
fprintf(f,'file,fold,start_s,actual,A_pred,B_pred,A_Normal,A_Load,A_Imbalance,A_Stall,B_Normal,B_Load,B_Imbalance,B_Stall\n');
for i=1:numel(names)
    [~,a]=max(p2(i,:));[~,b]=max(p3(i,:));
    time='';if st(i)>=0,time=sprintf('%g',st(i));end
    fprintf(f,'%s,%d,%s,%s,%s,%s',names{i},fold(i),time,cl{y(i)},cl{a},cl{b});
    fprintf(f,',%.12g',[p2(i,:) p3(i,:)]);fprintf(f,'\n');
end
end

function v4_folds(file,M)
f=fopen(file,'wt');if f<0,error('Khong ghi duoc tep tach luot.');end
c=onCleanup(@()fclose(f));
fprintf(f,'fold,train_runs,test_runs,A_training_windows,test_60_windows\n');
fprintf(f,'%d,%d,%d,%d,%d\n',M');
end

function K=v4_eight(root,m2,m3,out)
folder=fullfile(root,'kiemtra8');
[names,fr,yr]=v4_list(fullfile(folder,'luot8.csv'),8);
train=v4_list(fullfile(root,'luot.csv'),104);
if any(ismember(names,train)),error('Tep thu trung tep hoc.');end
[X,r,~]=v4_data(folder,names);
q=r==60;
K=v4_compare(v4_predict(m2,X(q,:),r(q)),v4_predict(m3,X(q,:),r(q)),yr,names);
fprintf('8 luot bo sung, tach khoi 104 luot. Chi dung phan 60 RPM. Khong co Stall.\n');
v4_line('A. Hoc 30 va 90',K.hai_moc.luot);
v4_line('B. Hoc ca ba moc',K.ba_moc.luot);
v4_csv(fullfile(out,'thu8_60.csv'),names,fr,-ones(8,1),yr,K.hai_moc.luot.P,K.ba_moc.luot.P);
end
function v4_require(ok)
if ~ok,error('Sai thu tu du lieu hoac diem khong hop le.');end
end

function [K,P]=v4_predict_record(a,m)
% Evaluate measured constant-SET portions. Use the recorded SET, never a
% nearest anchor or a manually relabelled recording. No new labels inferred
% for changing SET, missing samples, or speeds outside calibration.
if any(a(:,3)<30 | a(:,3)>90)
    error('Co SET ngoai 30-90 RPM. Khong ngoai suy. Can du lieu thuc o toc do thap.');
end
idx=[1;find(diff(a(:,3))~=0)+1;size(a,1)+1];
st=[];r=[];X=zeros(0,10);skipped=0;
for i=1:numel(idx)-1
    block=a(idx(i):idx(i+1)-1,:);
    level=block(1,3);
    if i==1,base=0;else,base=block(1,2);end
    count=floor((block(end,2)+.050001-base-2)/2);
    if count<1,skipped=skipped+1;continue;end
    for j=1:count
        start=round((base+2*j)*1000)/1000;
        b=block(block(:,2)>=start-1e-7 & block(:,2)<start+2-1e-7,:);
        x=v4_one(b,level,start);
        X(end+1,:)=x;r(end+1,1)=level;st(end+1,1)=start;
    end
end
if isempty(st),error('Can it nhat 4 giay SET co dinh. Nen co tu 6 giay.');end
P=v4_predict(m,X,r);[score,pred]=max(P,[],2);
K.start_s=st;K.set=r;K.pred=pred;K.score=score;K.X=X;K.P=P;
K.noi_suy=~ismember(r,m.rpm);K.labels=m.labels;K.so_bac_qua_ngan=skipped;
fprintf('Ban 3 moc hoc du 104 luot | Nhan theo tung cua so du 2 giay\n');
fprintf('Giay      SET   Nhan tho     Normal    Load   Imbalance   Stall   Ghi chu\n');
for i=1:numel(st)
    note='';
    if K.noi_suy(i),note='NOI SUY - CHUA KIEM CHUNG';end
    if score(i)<.60,note=['CHUA RO ' note];end
    fprintf('%6.2f %6.1f   %-10s %7.2f%% %7.2f%% %8.2f%% %7.2f%%   %s\n',...
        st(i),r(i),m.labels{pred(i)},100*P(i,:),note);
end
if skipped>0,fprintf('Bo qua %d doan SET qua ngan.\n',skipped);end
fprintf('Diem cua mo hinh. Neu file da dung de hoc, day chi la thu chuc nang.\n');
end

function v4_graph(K)
% Optional MATLAB-only view. No graphics needed for the calculations.
if exist('OCTAVE_VERSION','builtin'),return;end
try
    if ~usejava('desktop'),return;end
    figure('Color','w','NumberTitle','off','Name','Kiem tra 60 RPM | 4 cua so moi luot',...
        'Position',[90 90 1080 485]);
    for j=1:2
        if j==1,s=K.hai_moc.luot;name='Hoc 30 va 90';
        else,s=K.ba_moc.luot;name='Hoc 30, 60 va 90';end
        ax=subplot(1,2,j);M=s.cm;
        U=bsxfun(@rdivide,M,sum(M,2));
        imagesc(ax,U,[0 1]);axis(ax,'square');
        t=linspace(0,1,128)';colormap(ax,[.94-.9*t .97-.57*t 1-.63*t]);
        set(ax,'XTick',1:4,'YTick',1:4,'XTickLabel',K.labels,'YTickLabel',K.labels,'TickLength',[0 0]);
        xlabel(ax,'Du doan tai 60 RPM');ylabel(ax,'Thuc te');
        title(ax,sprintf('%s | %d/%d (%.2f%%)',name,s.dung,s.tong,100*s.dung/s.tong));
        for a=1:4
            for b=1:4
                c=[.08 .16 .24];if U(a,b)>.55,c=[1 1 1];end
                text(ax,b,a,sprintf('%d\n%.1f%%',M(a,b),100*U(a,b)),'HorizontalAlignment','center',...
                    'FontWeight','bold','Color',c,'FontSize',12);
            end
        end
    end
catch e
    fprintf('Da luu ket qua, khong mo duoc hinh. %s\n',e.message);
end
end
