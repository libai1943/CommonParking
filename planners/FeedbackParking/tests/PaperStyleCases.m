function [cases,geometries] = PaperStyleCases()
% Mechanism examples using the paper's vehicle/gains and Table 2 bay sizes.
% Initial poses and exact wall offsets below are explicitly reconstructed
% examples, not claimed digitizations of unpublished numerical source data.
cfg=BenchmarkConfig();v=cfg.vehicle;v.lw=2.91;v.lr=0.97;v.lf=1.14;
v.lb=1.86;v.length=v.lw+v.lf+v.lr;v.phimax=0.55;
v.kappa_max=tan(v.phimax)/v.lw;v.turning_radius_min=1/v.kappa_max;
c=struct('id',101,'name','Paper-style tight parallel','vehicle',v, ...
    'task',struct('x0',2.8,'y0',-7,'theta0',pi/2,'xf',0,'yf',0,'thetaf',pi/2));
c.obstacle=struct('num_obs',3,'obs',{{rect(-4,1.3,-20,-1.3), ...
    rect(-4,1.3,4.8,20),rect(-4,-1.5,-20,20)}});
g=struct('applicable',true,'reason','Reconstructed quadrangular parallel bay.', ...
    'origin',[0,0],'T',eye(2),'corner',[1.3,4.8],'target_x',2.8, ...
    'bounds',[-1.5,4.63;-12,11],'initial_exit_direction',1, ...
    'initial_start_direction',1,'ready_reference','center', ...
    'source','paper_vehicle_and_table2_with_disclosed_reconstructed_geometry');
cases={c};geometries={g};
c.id=102;c.name='Paper-style back-in perpendicular';
c.task=struct('x0',7,'y0',-7,'theta0',pi/2,'xf',0,'yf',0,'thetaf',0);
c.obstacle=struct('num_obs',3,'obs',{{rect(-5,4.3,-20,-1.37), ...
    rect(-5,4.3,1.37,20),rect(-5,-1.2,-20,20)}});
g.reason='Reconstructed quadrangular perpendicular bay.';
g.corner=[4.3,1.37];g.target_x=4.3+3.66/2;g.bounds=[-1.2,11.2;-12,6.5];
cases{end+1}=c;geometries{end+1}=g;
c=cases{1};g=geometries{1};c.id=103;c.name='Paper-style wide parallel';
c.obstacle.obs{2}=rect(-4,1.3,5.85,20);
g.corner=[1.3,5.85];g.bounds(2,2)=12;
g.reason='Table 2 wide parallel slot: 7.15 m long, with the same rear offset.';
cases{end+1}=c;geometries{end+1}=g;
end

function ob=rect(x0,x1,y0,y1)
ob=struct('x',[x0,x1,x1,x0,x0],'y',[y0,y0,y1,y1,y0]);
end
