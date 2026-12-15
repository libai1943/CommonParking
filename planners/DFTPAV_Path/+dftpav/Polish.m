function [variables,cost,flag,output,gradient,detail,report]=Polish(variables,cost,flag,output,gradient,detail,problem,options)
report=struct('triggered',false,'accepted',false);
if flag<=0||~isfield(detail,'optimization_mesh')||cp.Budget('remaining')<15,return;end
vehicle=problem.caseData.vehicle;
curvatureHeadroom=vehicle.kappa_max^2*(1-problem.options.curvatureReserve^2);
physicalRisk=detail.maximum_sampled_constraint_values(4)>curvatureHeadroom;
contacts=~parking.FootprintClearance(detail.optimization_mesh.poses,problem.caseData,0);
if ~physicalRisk&&~contacts,return;end
report.triggered=true;
report.original_flag=flag;
report.original_cost=cost;
report.original_iterations=output.iterations;
report.curvature_risk=physicalRisk;
report.buffered_contact=contacts;
settings=optimoptions(options,'MaxIterations',2200,'FunctionTolerance',1e-7,'StepTolerance',1e-7);
[candidate,candidateCost,candidateFlag,candidateOutput]=fminunc(@(state)dftpav.Objective(state,problem),variables,settings);
report.refinement_flag=candidateFlag;
report.refinement_cost=candidateCost;
report.refinement_iterations=candidateOutput.iterations;
if candidateFlag<=0||~isfinite(candidateCost)||candidateCost>=cost,return;end
[~,candidateGradient,candidateDetail]=dftpav.Objective(candidate,problem);
report.accepted=true;
variables=candidate;cost=candidateCost;flag=candidateFlag;output=candidateOutput;
gradient=candidateGradient;detail=candidateDetail;
output.iterations=output.iterations+report.original_iterations;
end
