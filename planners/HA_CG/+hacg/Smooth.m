function [raw,details]=Smooth(c,seed,opt)
% Dolgov et al. (2010) Sec.3.1-3.4: coarse point CG, collision anchoring, fine fixed-node CG.
cp.Budget('check');
opt=parking.Options(struct('coarseSpacing',0.4,'fineSpacing',0.08, ...
    'maxIterations',600,'gradientTolerance',1e-3,'stepTolerance',1e-7, ...
    'maxAnchorPasses',12,'wObstacle',0.15,'obstacleRange',1.1, ...
    'wCurvature',3000,'wCurvatureMin',0,'wSmooth',0.5, ...
    'wVoronoi',0.2,'voronoiRange',4,'alpha',1, ...
    'curvatureTarget',c.vehicle.kappa_max),opt);
clock=tic;field=hacg.VoronoiField(c);t=c.task;start=[t.x0 t.y0 t.theta0];
% Sections 3.1 and 3.4 operate on spatial vertices. Keep gear changes exact.
% Sampling a full time grid here makes almost coincident chords near stops
% and leaves no new vertices for the subsequent interpolation problem.
N=opt.constraintNodes;
P0=seed.primitives;P0=P0(abs(P0(:,1))>1e-11,:);
ends=[0;cumsum(abs(P0(:,1)))];
cuts=[1;find(diff(sign(P0(:,1)))~=0)+1;numel(ends)];
edges=ends(cuts);directions=sign(P0(cuts(1:end-1),1));
parts=ceil(diff(edges)/opt.coarseSpacing);
% Leave at least one interpolation vertex in every coarse interval.
if sum(parts)>floor((N-1)/2)
    parts=cp.AllocateKnots(diff(edges),floor((N-1)/2)+1,2)-1;
end
[scoarse,d]=subdivide(edges,directions,parts);
q=cp.ArcPose(start,seed.primitives,scoarse);
[coarse,coarseInfo]=stage(q,d,scoarse,false(size(q,1),1),seed,'coarse');
% Only the returned coarse vertices are fixed. A biarc's internal join
% is a representation detail, not another vertex of the coarse CG solution.
boundaries=coarseInfo.returned_mileage;
parts=cp.AllocateKnots(diff(boundaries),N,3)-1;
[s,d,fixed]=subdivide(boundaries,d,parts);
q=cp.ArcPose(start,coarse.primitives,s);
assert(numel(s)==N && nnz(fixed)==numel(boundaries) && any(~fixed));
opt.wCurvatureMin=1;opt.wObstacle=0;opt.wVoronoi=0;opt.wSmooth=0;
[raw,fineInfo]=stage(q,d,s,fixed,coarse,'fine');
fineInfo.coarse_indices=find(fixed);
details=struct('reference','Dolgov et al. (2010) Sec.3, Eq.(1),(2),(6)', ...
    'cg_variant','handwritten PR+ with Armijo backtracking', ...
    'coarse',coarseInfo,'fine',fineInfo,'runtime',toc(clock),'options',opt, ...
    'representation_adapter','tangent-matched biarcs, spatial CG interpolation and a separate uniform output clock');
    function [result,info]=stage(reference,gear,arcS,fixed,fallback,name)
        n=size(reference,1);cuts=[1;find(diff(gear)~=0)+1;n];
        fixed(cuts)=true;
        initialFree=nnz(~fixed);
        P=reference(:,1:2);runs=cell(0,1);accepted=false;totalMoved=0;diagnostics=cell(0,1);
        for pass=1:opt.maxAnchorPasses
            if cp.Budget('remaining')<cp.Budget('reserve'),break;end
            free=repmat(~fixed,1,2);baseP=P;baseP(fixed,:)=reference(fixed,1:2);
            if any(free,'all')
                [z,cg]=hacg.ConjugateGradient(@objective,baseP(free),opt);P=baseP;P(free)=z;
            else
                P=baseP;cg=struct('exitflag',3,'message','all_states_anchored','iterations',0);
            end
            runs{end+1}=cg; %#ok<AGROW>
            Q=[P reference(:,3)];A=P(2:end-1,:)-P(1:end-2,:);B=P(3:end,:)-P(2:end-1,:);
            la=max(vecnorm(A,2,2),1e-9);lb=max(vecnorm(B,2,2),1e-9);
            tangent=gear(1:end-1).*A.*lb./la+gear(2:end).*B.*la./lb;
            angle=atan2(tangent(:,2),tangent(:,1));Q(2:end-1,3)=angle;
            Q(fixed,3)=reference(fixed,3);
            [pp,bad,pieces]=parking.BiarcLift(Q,gear,c.vehicle.kappa_max);
            for e=1:n-1
                if fixed(e)&&fixed(e+1)
                    pieces{e}=parking.SlicePrimitives(fallback.primitives,arcS(e),arcS(e+1));bad(e)=false;
                end
            end
            pp=vertcat(pieces{:});
            diagnostics{end+1}=struct('bad_biarcs',find(bad),'candidate',Q,'primitives',pp,'fixed',fixed); %#ok<AGROW>
            [~,gaps]=parking.FootprintClearance(Q,c,opt.validationClearance);
            contacts=gaps<=opt.validationClearance;
            bad=bad(:)|cellfun(@isempty,pieces(:))|contacts(1:end-1)|contacts(2:end);
            if ~any(bad)
                trial=fallback;trial.primitives=pp;trial.success=true;
                endpoint=cp.ArcPose(start,pp,sum(abs(pp(:,1))));
                angleError=endpoint(3)-c.task.thetaf;
                if max(abs(pp(:,2)))<=c.vehicle.kappa_max+1e-10 && ...
                        norm(endpoint(1:2)-[c.task.xf c.task.yf])<1e-7 && ...
                        abs(atan2(sin(angleError),cos(angleError)))<1e-7
                    result=trial;accepted=true;totalMoved=max(vecnorm(P-reference(:,1:2),2,2));break;
                end
                bad(:)=true;
            end
            before=fixed;
            for e=find(bad)',fixed(max(1,e-1):min(n,e+2))=true;end
            P(fixed,:)=reference(fixed,1:2);
            if isequal(before,fixed),break;end
        end
        if ~accepted
            result=fallback;Q=reference;returnedS=arcS;
        else
            returnedS=[0;cumsum(cellfun(@(p)sum(abs(p(:,1))),pieces(:)))];
        end
        info=struct('name',name,'passes',numel(runs),'runs',{runs},'accepted',accepted, ...
            'initial_free_vertices',initialFree,'returned_mileage',returnedS, ...
            'anchored_fraction',mean(fixed),'max_node_displacement',totalMoved, ...
            'returned_input',~accepted||totalMoved<1e-5,'diagnostics',{diagnostics},'returned_knots',Q);
        function [f,g]=objective(z)
            Z=baseP;Z(free)=z;[f,G]=hacg.Objective(Z,gear,c,field,opt);
            g=G(free);
        end
    end
end

function [s,gear,anchor]=subdivide(edges,directions,parts)
% Include each requested vertex once, assigning gear to intervals only.
assert(all(diff(edges)>0) && all(parts>=1) && numel(directions)==numel(parts));
indices=[1;1+cumsum(parts(:))];
s=zeros(indices(end),1);gear=zeros(indices(end)-1,1);
anchor=false(size(s));anchor(indices)=true;
for k=1:numel(parts)
    rows=indices(k):indices(k+1);
    s(rows)=linspace(edges(k),edges(k+1),parts(k)+1)';
    gear(rows(1:end-1))=directions(k);
end
assert(all(diff(s)>0) && all(abs(gear)==1));
end
