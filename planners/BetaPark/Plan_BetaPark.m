function result=Plan_BetaPark(c)
% Gomez-Bravo et al., RAS 2008 (9), (10), (17)-(19), (23)-(26).
% Continuous-curvature stage only, with the shared collision-free input.
result=cp.EmptyResult('BetaPark',c.id,'trajectory');o=hpocp.Config();
raw=cp.InitialSearch(c,o.search);
if ~raw.success,result.status.code='seed_failure';return;end
result=betapark.FitArcChain(c,raw.primitives);
end
