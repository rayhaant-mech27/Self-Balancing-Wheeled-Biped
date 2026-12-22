% Open this file in MATLAB R2024b and press Run (F5).
% Computes the response online, then opens the full CAD scene for playback.
projectFolder=fileparts(mfilename('fullpath'));
cd(fullfile(projectFolder,'matlab'));setup_project;
run_biped_demo(false);
