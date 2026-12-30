function BuildGuoStrategy(zigExecutable)
% Rebuild the GuoStrategy front end. Scalar/MATLAB API, no task data.
folder=fileparts(mfilename('fullpath'));source=fullfile(folder,'guostrategy_mex.cpp');
output=getenv('COMMONPARKING_NATIVE_DIR');
if ~isempty(output)
 folder=output;if ~isfolder(folder),mkdir(folder);end
 addpath(folder);
end
if nargin==0||isempty(zigExecutable)
 mex('-R2017b',source,'-outdir',folder,'-output','guostrategy_mex');
else
 assert(ispc && isfile(zigExecutable),'Zig option requires Windows and a valid zig.exe');
 oldA=getenv('ZIG_GLOBAL_CACHE_DIR');oldB=getenv('ZIG_LOCAL_CACHE_DIR');
 a=onCleanup(@()setenv('ZIG_GLOBAL_CACHE_DIR',oldA));b=onCleanup(@()setenv('ZIG_LOCAL_CACHE_DIR',oldB));
 setenv('ZIG_GLOBAL_CACHE_DIR',fullfile(folder,'zig-cache'));setenv('ZIG_LOCAL_CACHE_DIR',fullfile(folder,'zig-local-cache'));
 lib=fullfile(matlabroot,'extern','lib','win64','microsoft');
 args={'c++','-shared','-O2','-std=c++14','-static','-Wno-dll-attribute-on-redeclaration','-I',fullfile(matlabroot,'extern','include'),source,fullfile(lib,'libmex.lib'),fullfile(lib,'libmx.lib'),'-o',fullfile(folder,['guostrategy_mex.',mexext])};
 proc=System.Diagnostics.ProcessStartInfo;proc.FileName=zigExecutable;
 proc.Arguments=strjoin(cellfun(@(s)['"',strrep(s,'"',''),'"'],args,'UniformOutput',false),' ');proc.UseShellExecute=false;proc.CreateNoWindow=true;
 job=System.Diagnostics.Process;job.StartInfo=proc;job.Start();job.WaitForExit();ec=job.ExitCode;job.Dispose();assert(ec==0,'GuoStrategy compilation failed');
end
end
