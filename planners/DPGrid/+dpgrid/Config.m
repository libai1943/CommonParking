function o=Config()
% Schildbach & Borrelli, IV 2016: lexicographic backward dynamic programming.
o.padding=5;o.coarseSpacing=.8;o.coarseAngles=12;
o.fineSpacing=.2;o.fineRadius=3;o.fineAngles=24;
o.headingTolerance=.01;o.obstacleMargin=.1;o.maximumLayers=20;o.maximumSeconds=180;
o.outputSpacing=.05;
o=cp.Tune('DPGrid',o);
o=cp.ApplyBudget(o);
end
