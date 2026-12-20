% Detector AP on all 463 test images and on the test images without a near-duplicate training frame (thumbnail corr > 0.99).
clear; clc;
DATASET_DIR = "D:\Documents\Disertatie\Matlab\fsae_cones";
CORR_TH     = 0.99;
THRESH      = 0.5;
cd("D:\Documents\Disertatie\Matlab");

classNames = readYamlNames(fullfile(DATASET_DIR, "data.yaml"));
S = load("coneDetector.mat", "detector");  detector = S.detector;

fprintf('Building thumbnails...\n');
[thTest, fTest]  = thumbs(fullfile(DATASET_DIR, "test",  "images"));
[thTrain, ~]     = thumbs(fullfile(DATASET_DIR, "train", "images"));
C = thTest * thTrain.';                       % rows unit-norm, zero-mean
maxC = max(C, [], 2);
dup  = maxC > CORR_TH;
fprintf('Test images: %d | near-duplicates of a training image (corr > %.2f): %d | clean: %d\n', ...
    numel(dup), CORR_TH, nnz(dup), nnz(~dup));

dsTest = loadYoloSplit(fullfile(DATASET_DIR, "test"), classNames, fTest);
execEnv = 'cpu'; try, gpuDevice; execEnv = 'gpu'; catch, end
fprintf('Detecting on all test images...\n');
resAll = detect(detector, dsTest, Threshold=THRESH, ExecutionEnvironment=execEnv);
mAll   = evaluateObjectDetection(resAll, dsTest);
dsClean = subset(dsTest, find(~dup));
mClean  = evaluateObjectDetection(resAll(~dup,:), dsClean);

report('ALL test images', mAll);
report('CLEAN test images (near-duplicates removed)', mClean);

save('D:\Documents\Disertatie\bags\eval_clean_mAP.mat', 'mAll', 'mClean', 'dup', 'maxC', 'fTest', 'CORR_TH', 'THRESH');
fprintf('\nSaved D:\\Documents\\Disertatie\\bags\\eval_clean_mAP.mat\n');

function report(titleTxt, m)
    ap = m.ClassMetrics.APOverlapAvg;
    if iscell(ap), ap = cellfun(@mean, ap); end
    cn = string(m.ClassMetrics.Properties.RowNames);
    fprintf('\n%s:\n', titleTxt);
    for i = 1:numel(cn), fprintf('  %-18s AP = %.3f\n', cn(i), ap(i)); end
    b = ap(cn=="Blue_Cone"); y = ap(cn=="Yellow_Cone");
    fprintf('  Boundary cones (blue+yellow) mean AP = %.3f\n', mean([b y]));
    fprintf('  mAP excluding Unknown              = %.3f\n', mean(ap(cn~="Unknown")));
    fprintf('  mAP all classes                    = %.3f\n', mean(ap));
end

function [T, files] = thumbs(imgDir)
    d = [dir(fullfile(imgDir,"*.jpg")); dir(fullfile(imgDir,"*.png")); dir(fullfile(imgDir,"*.jpeg"))];
    files = string(fullfile(imgDir, {d.name}'));
    T = zeros(numel(d), 32*32, 'single');
    for i = 1:numel(d)
        I = imread(files(i));
        if size(I,3) == 3, I = rgb2gray(I); end
        v = single(imresize(I, [32 32]));  v = v(:)' - mean(v(:));
        T(i,:) = v / max(norm(v), eps);
        if mod(i,1000) == 0, fprintf('  %d/%d\n', i, numel(d)); end
    end
end

function ds = loadYoloSplit(splitDir, classNames, files)
    lblDir = fullfile(splitDir, "labels");
    n = numel(files);  nC = numel(classNames);
    T = table('Size', [n, nC], 'VariableTypes', repmat("cell",1,nC), 'VariableNames', cellstr(classNames));
    info0 = imfinfo(files(1));  W = info0.Width;  H = info0.Height;
    for i = 1:n
        for c = 1:nC, T.(classNames{c}){i} = zeros(0,4); end
        [~, base, ~] = fileparts(files(i));
        lp = fullfile(lblDir, base + ".txt");
        if isfile(lp)
            v = sscanf(fileread(lp), '%f');
            if ~isempty(v) && mod(numel(v),5) == 0
                M = reshape(v, 5, [])';
                for r = 1:size(M,1)
                    cn = classNames{M(r,1)+1};
                    cx = M(r,2)*W; cy = M(r,3)*H; w = M(r,4)*W; h = M(r,5)*H;
                    T.(cn){i} = [T.(cn){i}; [cx-w/2, cy-h/2, w, h]];
                end
            end
        end
    end
    ds = combine(imageDatastore(files), boxLabelDatastore(T));
end

function names = readYamlNames(yamlFile)
    lines = splitlines(string(fileread(yamlFile)));
    idx = find(startsWith(strtrim(lines), "names:"), 1);
    rest = strtrim(erase(strtrim(lines(idx)), "names:"));
    rest = erase(rest, ["[", "]", "'", """"]);
    names = string(strtrim(split(rest, ",")))';
end
