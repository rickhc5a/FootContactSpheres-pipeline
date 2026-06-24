function [time, cols] = read_sto(path)
% READ_STO  Read an OpenSim .sto or .mot file.
%   [time, cols] = read_sto(path)
%
%   Returns:
%     time - Nx1 double array of time values
%     cols - struct where each field is a column name with its data vector

fid = fopen(path, 'r');
if fid < 0
    error('Cannot open file: %s', path);
end

lines = {};
tline = fgetl(fid);
while ischar(tline)
    lines{end+1} = tline; %#ok<AGROW>
    tline = fgetl(fid);
end
fclose(fid);

% Find endheader line
hdr = -1;
for i = 1:length(lines)
    if contains(lower(lines{i}), 'endheader')
        hdr = i;
        break;
    end
end
if hdr < 0
    error('endheader not found in: %s', path);
end

% Check if the line after endheader has column names or data
name_line = strtrim(lines{hdr + 1});
parts = strsplit(name_line, '\t');
first_val = str2double(parts{1});

if ~isnan(first_val)
    % Column names are on the line before endheader
    name_line   = strtrim(lines{hdr});
    data_start  = hdr + 1;
else
    data_start = hdr + 2;
end

col_names = strsplit(name_line, '\t');
col_names = strtrim(col_names);

% Read numeric data
data = [];
for i = data_start:length(lines)
    row_str = strtrim(lines{i});
    if isempty(row_str), continue; end
    row = str2double(strsplit(row_str, '\t'));
    if any(~isnan(row))
        data(end+1, :) = row; %#ok<AGROW>
    end
end

if isempty(data)
    time = [];
    cols = struct();
    return;
end

time = data(:, 1);
cols = struct();
for j = 1:min(length(col_names), size(data, 2))
    fname = matlab.lang.makeValidName(col_names{j});
    if isempty(fname), continue; end
    cols.(fname) = data(:, j);
end
end
