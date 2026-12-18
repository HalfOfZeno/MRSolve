try, writelines("MRQ stopped (mhb queue, dash3 done) " + string(datetime('now')), 'C:\MR003_CAD\ram_lock.txt'); catch, end
mrqStop = true;
