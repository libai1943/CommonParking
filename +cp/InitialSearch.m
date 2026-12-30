function raw=InitialSearch(c,~)
% Recompute the hybrid A* search for every invocation, including repeats.
% The common seed uses 80 percent of the physical curvature bound.
cp.LiveStage('begin','hybrid_search');
raw=cp.SearchSeed(c);
cp.LiveStage('finish','hybrid_search',raw);
end
