function prepare_simulation_xml()
% Remove pose-setting mates ONLY in a separate exported XML copy.
root=fileparts(fileparts(mfilename('fullpath')));
src=fullfile(root,'cad','Complete_Assembly.xml');
txt=fileread(src);
names={'Angle2','Coincident15'};types={'Angle','Coincident'};
for k=1:numel(names)
 pattern=['<' types{k} ' name="' names{k} '">[\s\S]*?</' types{k} '>'];
 assert(numel(regexp(txt,pattern,'match'))==1,'Expected exactly one mate named %s',names{k});
 txt=regexprep(txt,pattern,'');
end
fid=fopen(fullfile(root,'cad','Complete_Assembly_motion.xml'),'w');fprintf(fid,'%s',txt);fclose(fid);
fprintf('Created simulation copy without Angle2 and Coincident15. Source CAD and original XML unchanged.\n');
end
