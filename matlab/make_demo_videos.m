function make_demo_videos(pythonExecutable)
% Optional renderer for the earlier standalone MATLAB CSV studies.
% Requires Python with numpy/matplotlib and FFmpeg on PATH.
% For the main Simscape demonstration use run_biped_demo(true).
if nargin<1,pythonExecutable='python';end
root=setup_project();script=fullfile(root,'videos','render_saved_states.py');
assert(~contains(pythonExecutable,'"'),'Invalid Python executable path');
[status,message]=system(sprintf('"%s" "%s"',pythonExecutable,script));
fprintf('%s',message);assert(status==0,'Check Python, numpy, matplotlib and FFmpeg installation.');
end
