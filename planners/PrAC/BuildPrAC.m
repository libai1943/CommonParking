function lib=BuildPrAC(grid,rate,H,R)
% A0016, Botros & Smith (2023), Sec. V-A, Eq. (7).
% Compute a task-independent SE(2) lattice library. No map or query read.
if nargin==0,grid=0.4;rate=0.75;H=16;R=6;end
cfg=BenchmarkConfig();k=rate*cfg.vehicle.kappa_max;
M=H/4;d=2*pi/H;t=1.1;
[ix,iy,iz]=ndgrid(-R:R,-R:R,0:H-1);
v=[ix(:) iy(:) iz(:)]; v(all(v(:,1:2)==0,2),:)=[];
nv=size(v,1); allcost=inf(M,nv); act=cell(M,nv);
for s=1:M
 for j=1:nv
    a=[0 0 (s-1)*d];q=v(j,:).*[grid,grid,d];
    [p,c]=hacg.ReedsSheppCandidates(a,q,k);
    if isempty(c),continue;end
    [allcost(s,j),i]=min(c);act{s,j}=p{i};
 end
end
% Article VI-B. Keep a target if some canonical start is close to direct.
valid=min(allcost,[],1)'<=1.2*grid*hypot(v(:,1),v(:,2));
v=v(valid,:);cost=allcost(:,valid);act=act(:,valid);
N=size(v,1);L=M*N;
% Pairs made by valid concatenation and the corresponding relative action.
I=[];J=[];Y=[];A=[];
for i=1:N
 s0=1+mod(v(i,3),M);m=floor(v(i,3)/M);
 D=round([cos(m*pi/2) sin(m*pi/2);-sin(m*pi/2) cos(m*pi/2)]);
 z=[v(:,1:2)*D+v(i,1:2), mod(v(:,3)+m*M,H)];
 [ok,j]=ismember(z,v,'rows');q=find(ok);n=numel(q);
 I=[I;i*ones(n,1)];J=[J;j(ok)];Y=[Y;(s0-1)*N+q];A=[A;cost(s0,q)'];
end
X=[]; % columns x_ij^s use index in each start's block of z_i variables
for s=1:M
 sd=cost(s,:)'; w=(s-1)*N; z=(1:N)';
 ok=sd(I)+A <=t*sd(J)+1e-10;
 X=[X;zeros(N,1) z+w z+w sd;I(ok)+w J(ok)+w Y(ok) A(ok)];
end
E=size(X,1);i=X(:,1);j=X(:,2);y=X(:,3);a=X(:,4);q=(1:E)';nn=i>0;
c=reshape(cost.',[],1);src=zeros(E,1);src(nn)=c(i(nn));
big=max(0,t*src+a-c(j)); % tight M from (7d)
% x: 1:E; y: E+(1:L); z: E+L+(1:L); K:last.
nvar=E+2*L+1;U=E+L;
B=sparse([q;q;E+q;E+q;E+q(nn);2*E+ceil((1:L)'/N);2*E+(1:M)'], ...
 [q;E+y;q;U+j;U+i(nn);E+(1:L)';repmat(nvar,M,1)], ...
 [ones(E,1);-ones(E,1);big;-ones(E,1);ones(sum(nn),1);ones(L,1);-ones(M,1)],2*E+M,nvar);
b=[zeros(E,1);big-a;zeros(M,1)];
F=sparse(j,q,ones(E,1),L,nvar);
l=[zeros(U,1);c;0];u=[ones(U,1);t*c;N];
obj=zeros(nvar,1);obj(end)=1;
opt=optimoptions('intlinprog','Display','off','MaxTime',110,'RelativeGapTolerance',1e-7);
[x,~,flag,info]=intlinprog(obj,1:U,B,b,F,ones(L,1),l,u,opt);
assert(~isempty(x)&&flag>0&&max(B*x-b)<1e-4&&max(abs(F*x-1))<1e-6,'No feasible MTSCS incumbent.');
sel=reshape(x(E+(1:L))>.5,N,M);
lib=struct('grid',grid,'rate',rate,'H',H,'R',R,'t',t,'k',k,'M',M,'d',d, ...
 'targets',N,'K',round(x(end)),'flag',flag,'gap',info.relativegap,'edges',E);
for s=1:M
 ids=find(sel(:,s));lib.actions{s}=act(s,ids);lib.endpoints{s}=v(ids,:);lib.cost{s}=cost(s,ids);
end
fprintf('N=%d K=%d Edges=%d flag=%d gap=%g. Control set sizes:',N,lib.K,E,flag,lib.gap);disp(sum(sel));
save(fullfile(fileparts(mfilename('fullpath')),'PrAC_library.mat'),'lib');
end

