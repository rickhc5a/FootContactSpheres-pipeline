% vtpbinary2ascii.m
% ------------------
% Convert VTP files from binary (appended) to ASCII format.
%
% MATLAB does not include the VTK library natively, so this script uses
% the system's Python + vtk package to perform the conversion. If Python
% is not available, it prints instructions for a manual workaround.
%
% Run from the directory containing the .vtp files:
%   cd patas/Geometry
%   run ../../translated/vtpbinary2ascii.m
%
% Alternatively, open each .vtp in ParaView and re-export as ASCII XML.

vtp_files = dir('*.vtp');

if isempty(vtp_files)
    fprintf('No .vtp files found in the current directory.\n');
    return;
end

% Try to convert using Python+VTK via system call
py_script = tempname;
fid = fopen([py_script '.py'], 'w');
fprintf(fid, 'import os, vtk\n');
fprintf(fid, 'for filename in os.listdir("."):\n');
fprintf(fid, '    if not filename.endswith(".vtp"): continue\n');
fprintf(fid, '    with open(filename) as f:\n');
fprintf(fid, '        if "format=""appended""" not in f.read(): continue\n');
fprintf(fid, '    print("Converting:", filename)\n');
fprintf(fid, '    reader = vtk.vtkXMLPolyDataReader()\n');
fprintf(fid, '    reader.SetFileName(filename)\n');
fprintf(fid, '    writer = vtk.vtkXMLPolyDataWriter()\n');
fprintf(fid, '    writer.SetFileName(filename)\n');
fprintf(fid, '    writer.SetInputConnection(reader.GetOutputPort())\n');
fprintf(fid, '    writer.SetDataModeToAscii()\n');
fprintf(fid, '    writer.Write()\n');
fclose(fid);

[status, result] = system(['python "' py_script '.py"']);
delete([py_script '.py']);

if status == 0
    fprintf('%s\n', result);
    fprintf('Conversion complete.\n');
else
    fprintf('Python/VTK not available. Manual steps:\n');
    fprintf('  1. Open each .vtp in ParaView (File > Open)\n');
    fprintf('  2. File > Save Data, choose VTK XML PolyData (.vtp)\n');
    fprintf('  3. In the save dialog, set "Data Mode" to ASCII\n');
    fprintf('  4. Overwrite the original file\n');
    fprintf('\nFiles that may need conversion:\n');
    for i = 1:length(vtp_files)
        fname = vtp_files(i).name;
        fid2  = fopen(fname, 'r');
        content = fread(fid2, '*char')';
        fclose(fid2);
        if contains(content, 'format="appended"')
            fprintf('  %s\n', fname);
        end
    end
end
