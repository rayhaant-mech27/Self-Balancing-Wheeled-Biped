function root=setup_project()
root=fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(root,'matlab'),fullfile(root,'cad'));
fprintf('Phase 1 project: %s\n',root);
end
