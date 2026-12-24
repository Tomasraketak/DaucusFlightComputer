CXX := g++
CXXFLAGS := -std=c++17 -O2 -Wall -Wextra -Wdouble-promotion

.PHONY: check test pinout sync sync-fix pycheck clean

check: sync test pinout pycheck

test: test_daucus
	./test_daucus

test_daucus: test_daucus.cpp ../common/daucus_kf.h ../common/daucus_protocol.h ../common/daucus_params.h ../common/daucus_tvc.h ../common/daucus_nmea.h
	$(CXX) $(CXXFLAGS) -o $@ test_daucus.cpp -lm

sync:
	@diff -q ../common/daucus_kf.h       ../Daucus_FC/daucus_kf.h
	@diff -q ../common/daucus_protocol.h ../Daucus_FC/daucus_protocol.h
	@diff -q ../common/daucus_params.h   ../Daucus_FC/daucus_params.h
	@diff -q ../common/daucus_tvc.h      ../Daucus_FC/daucus_tvc.h
	@diff -q ../common/daucus_nmea.h     ../Daucus_FC/daucus_nmea.h
	@diff -q ../common/daucus_usb_tx.h   ../Daucus_FC/daucus_usb_tx.h
	@diff -q ../common/daucus_usb_tx.h   ../Experiment_Flutter/daucus_usb_tx.h
	@diff -q ../common/daucus_protocol.h ../Experiment_Flutter/daucus_protocol.h
	@diff -q ../common/daucus_protocol.h ../Ground_Receiver/daucus_protocol.h
	@echo "OK    shared headers are in sync"

pinout:
	python3 ../tools/check_pinout.py

sync-fix:
	cp ../common/daucus_kf.h ../common/daucus_protocol.h ../common/daucus_params.h ../common/daucus_tvc.h ../common/daucus_nmea.h ../common/daucus_usb_tx.h ../Daucus_FC/
	cp ../common/daucus_protocol.h ../common/daucus_usb_tx.h ../Experiment_Flutter/
	cp ../common/daucus_protocol.h ../Ground_Receiver/

pycheck:
	python3 -m py_compile ../Diagnostics/daucus_diag.py ../Diagnostics/daucus_widgets.py ../Diagnostics/diag_tvc.py ../Diagnostics/tvc_sim.py ../Diagnostics/calib_fit.py ../tools/daucus_log.py
	python3 -c "import sys; sys.path.insert(0, '../tools'); import daucus_log as dl, struct; raw=struct.pack(dl.LOG_REC_FMT[:-1], 0xD2, 4, 7, 12345, 1.0, 2.0, 345.5, 0.5, -0.2, 0.0, 0.0, 0.0, -9.81, 0, 0, 0, 215, 491950600, 166068400, 97500, 120, 850, 9, 1, -35, 22); raw += struct.pack('<H', dl.crc16_ccitt(raw)); r = dl.decode_flight_record(raw); assert r and abs(r['pz'] - 345.5) < 1e-4 and abs(r['tvc_x_deg'] + 3.5) < 1e-4; print('OK    daucus_log.py binary codec verified')"
	python3 -c "import sys; sys.path.insert(0, '../Diagnostics'); import tvc_sim as ts; res = ts.optimize_tvc_pid(ts.RocketSpec()); assert res['sim_nom'].stable and res['sim_hi'].stable and res['sim_lo'].stable and res['phase_margin_deg'] >= 35.0; print('OK    tvc_sim.py PID optimizer verified: Kp=%.3f Ki=%.3f Kd=%.3f PM=%.0fdeg' % (res['kp'], res['ki'], res['kd'], res['phase_margin_deg']))"

clean:
	rm -f test_daucus
