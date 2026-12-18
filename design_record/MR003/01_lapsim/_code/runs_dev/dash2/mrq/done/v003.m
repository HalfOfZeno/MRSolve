f = 'C:\Users\yoges\Documents\FSAE_SimSuite\runs\_dev\dash\mrq\in\u002.m';
try, eval(fileread(f)); catch e, disp(getReport(e, 'extended', 'hyperlinks', 'off')); end
