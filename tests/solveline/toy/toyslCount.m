function toyslCount(file, name)
%TOYSLCOUNT Append a stage name to a counter file (tests count executions). Not a declared dependency.
fid = fopen(file, 'a'); fprintf(fid, '%s\n', name); fclose(fid);
end
