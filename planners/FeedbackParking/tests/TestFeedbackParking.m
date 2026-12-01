function summary = TestFeedbackParking()
% Tests source equations/connection before the common-case run.
here=fileparts(mfilename('fullpath'));root=fileparts(fileparts(fileparts(here)));
addpath(root);SetupCommonParking();addpath(here);
out=fullfile(here,'artifacts','mechanism');if ~exist(out,'dir'),mkdir(out);end
[cases,geos]=PaperStyleCases();o=feedbackparking.Config();
free=cases{1};free.obstacle=struct('num_obs',0,'obs',{{}});g=geos{1};
g.bounds=[-8,8;-20,20];g.corner_radius=1.4*free.vehicle.lb/2;
eq=feedbackparking.Trace([g.target_x,0,pi/2],0,1,'line',free,g,o);
assert(eq.success&&eq.length==0,'Target-line equilibrium is not preserved.');
line=feedbackparking.Trace([0.6,-7,pi/2-0.25],0,1,'line',free,g,o);
assert(line.success,'Source Eq.8 failed to converge in a source-compatible domain.');
assert(abs(line.q(end,1)-g.target_x)<o.linePositionTolerance);
co=feedbackparking.Connect([2.8,-4,1.55],0.01,[2.9,5,1.58],-0.01,free,g,o);
assert(co.success&&max(abs(co.endpoint_curvature_error))<1e-10);
assert(max(abs(co.q(1,:)-[2.8,-4,1.55]))<1e-10);
assert(max(abs(co.q(end,:)-[2.9,5,1.58]))<1e-10);
rec=repmat(struct('id',0,'name','','success',false,'code','','length',NaN, ...
    'cusps',NaN,'time_s',NaN,'endpoint_error',[]),numel(cases),1);
for k=1:numel(cases)
    c=cases{k};geom=geos{k};result=feedbackparking.Plan(c,o,geom);
    rec(k).id=c.id;rec(k).name=c.name;rec(k).success=result.status.success;
    rec(k).code=result.status.code;rec(k).time_s=result.computation_time_s;
    if result.status.success
        rec(k).length=result.path.s(end);rec(k).cusps=nnz(diff(result.path.gear));
        rec(k).endpoint_error=result.diagnostics.native_endpoint_error;
        assert(max(abs(rec(k).endpoint_error))<1e-10);
        assert(all(diff(result.path.s)>0));
        assert(max(abs(result.path.phi))<=c.vehicle.phimax+1e-9);
        assert(parking.FootprintClearance([result.path.x,result.path.y,result.path.theta],c,o.clearance));
    end
    save(fullfile(out,sprintf('PaperStyle%d.mat',k)),'result','c','geom');
    fprintf('Paper-style %d: %s (%0.3f s)\n',k,result.status.code,result.computation_time_s);
    drawCase(c,result,fullfile(out,sprintf('PaperStyle%d.png',k)));
end
summary=struct('source_equilibrium_passed',true,'line_convergence_passed',true, ...
    'line_switch_count',line.switch_count,'quintic_endpoint_curvature_passed',true, ...
    'source_examples',rec,'source_examples_all_solved',all([rec.success]));
fid=fopen(fullfile(out,'mechanism.json'),'w','n','UTF-8');fprintf(fid,'%s\n',jsonencode(summary,PrettyPrint=true));fclose(fid);
end

function drawCase(c,r,file)
f=figure('Visible','off','Color','w');ax=axes(f);hold(ax,'on');axis(ax,'equal');
for j=1:c.obstacle.num_obs,ob=c.obstacle.obs{j};patch(ax,ob.x,ob.y,[.85,.85,.85],'EdgeColor',[.6,.6,.6]);end
if r.status.success
    plot(ax,r.path.x,r.path.y,'b-','LineWidth',1.5);
    for j=round(linspace(1,numel(r.path.x),15))
        p=parking.VehiclePolygon([r.path.x(j),r.path.y(j),r.path.theta(j)],c.vehicle);plot(ax,p(:,1),p(:,2),'Color',[.2,.5,.8]);
    end
end
title(ax,[c.name,': ',r.status.code],'Interpreter','none');xlim(ax,[-3,12]);ylim(ax,[-12,12]);
exportgraphics(f,file,'Resolution',140);close(f);
end
