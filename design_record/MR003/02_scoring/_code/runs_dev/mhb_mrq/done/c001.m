c = fileread('C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\mhb\mrq\done\c000.m'); k1 = strfind(c, 'cm = carN.mass.components;'); k2 = strfind(c, '% ---- candidates on r6.3 model B'); assert(numel(k1) == 1 && numel(k2) == 1);
c = [c(1:k1 - 1), 'cm = carN.mass.components; disp(fieldnames(cm)''); disp({cm.name}); try, disp(struct2table(cm)); catch, end', newline, c(k2:end)]; eval(c);
