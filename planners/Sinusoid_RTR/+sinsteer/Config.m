function o=Config(v)
o=rtr.Config(v);o.seed=1990068;o.alphaLimit=.98;o.subdivisionSeconds=240;o.margin=1e-8;
o=cp.ApplyBudget(o);
end
