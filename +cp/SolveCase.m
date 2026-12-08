function result = SolveCase(name,c)
% Dispatch only released methods. Native exceptions become explicit failures.
name = upper(string(name));
switch name
    case "REEDSSHEPPBASELINE"
        canonical='ReedsSheppBaseline';planner=@cp.ReedsSheppBaseline;kind='path';
    case "FEEDBACKPARKING"
        canonical = 'FeedbackParking'; planner = @feedbackparking.ExportPlan;kind='path';
    case "GUIDANCERULES"
        canonical='GuidanceRules';planner=@guidance.Plan;kind='path';
    case "RRTSTARCONNECT"
        canonical = 'RRTStarConnect'; planner = @cp.RRTStarConnect;kind='path';
    case "NEURALFIELDPARKING"
        canonical = 'NeuralFieldParking'; planner = @cp.NeuralFieldParking;kind='path';
    case {"HA_CG","HA+CG"}
        canonical = 'HA_CG'; planner = @hacg.Plan;kind='path';
    case "LIOM"
        canonical = 'LIOM'; planner = @liom.Plan;kind='trajectory';
    case "LATTICEOCP"
        canonical = 'LatticeOCP'; planner = @lattice.Plan;kind='path';
    case "LAUMONDRS"
        canonical = 'LaumondRS'; planner = @laumond.Plan;kind='path';
    case "LAMIRAUXSMOOTH"
        canonical = 'LamirauxSmooth'; planner = @lamiraux.Plan;kind='path';
    case "CPRM"
        canonical = 'CPRM'; planner = @cprm.Plan;kind='path';
    case "DL_IAPS_PJSO"
        canonical = 'DL_IAPS_PJSO'; planner = @dliaps.Plan;kind='trajectory';
    case "TEB"
        canonical = 'TEB'; planner = @teb.Plan;kind='trajectory';
    case "SE2_NMPC"
        canonical = 'SE2_NMPC'; planner = @se2mpc.Plan;kind='trajectory';
    case "WGRRT"
        canonical = 'WGRRT'; planner = @wgrrt.Plan;kind='path';
    case "OSEHS"
        canonical = 'OSEHS'; planner = @osehs.Plan;kind='path';
    case "VPF"
        canonical = 'VPF'; planner = @vpf.Plan;kind='trajectory';
    case "RITP"
        canonical = 'RITP'; planner = @ritp.Plan;kind='trajectory';
    case "DPGRID"
        canonical = 'DPGrid'; planner = @dpgrid.Plan;kind='path';
    case "BL_DIJKSTRA"
        canonical = 'BL_Dijkstra'; planner = @bldijkstra.Plan;kind='path';
    case "TPCKC"
        canonical = 'TPCKC'; planner = @tpckc.Plan;kind='trajectory';
    case "DFTPAV_PATH"
        canonical = 'DFTPAV_Path'; planner = @dftpav.Plan;kind='path';
    case "HJBA"
        canonical = 'HJBA'; planner = @hjba.Plan;kind='path';
    case "BIRRT_HC"
        canonical = 'BiRRT_HC'; planner = @bihc.Plan;kind='path';
    case "TRIANGLEAREA"
        canonical = 'TriangleArea'; planner = @triangle.Plan;kind='trajectory';
    case "BOMP"
        canonical = 'BOMP'; planner = @bomp.Plan;kind='trajectory';
    case {"H_OBCA","OBCA"}
        canonical = 'H_OBCA'; planner = @hobca.Plan;kind='trajectory';
    case "CC_PRM"
        canonical='CC_PRM';planner=@ccp.Plan;kind='path';
    case "SINUSOID_RTR"
        canonical = 'Sinusoid_RTR'; planner = @sinsteer.Plan;kind='path';
    case "TDR_OBCA"
        canonical='TDR_OBCA';planner=@tdr.Plan;kind='trajectory';
    case "POINTPOTENTIALOCP"
        canonical = 'PointPotentialOCP'; planner = @ppocp.Plan;kind='trajectory';
    case "INDIRECTOCP"
        canonical = 'IndirectOCP'; planner = @indpark.Plan;kind='trajectory';
    otherwise
        error('CommonParking:UnknownPlanner','Unknown released planner: %s',name);
end
result = cp.EmptyResult(canonical,c.id,kind);
try
    result = planner(c);
catch problem
    result.status.message = problem.message;
    result.status.code = 'planner_exception';
    if strcmp(problem.identifier,'CommonParking:BudgetExceeded')
        result.status.code='planning_budget_exhausted';
    end
    result.diagnostics.exception = getReport(problem,'extended','hyperlinks','off');
end
end
