// Shared by both mobile dashboards. HTTP responses acknowledge dispatch only.
(function () {
    "use strict";

    function create({ state, transport, render, lock, toast, localize, close }) {
        let generation = 0, timer, session = "", revision = -1, starting = false;
        let lastSample, outstanding = false, timedOut = false;
        const t = localize;

        function statusText() {
            if (state.calibrating) return t("校准中", "Calibrating");
            if (state.imuResult === "success") return state.transportMode === "mock"
                ? t("模拟完成", "Simulated") : t("请重启飞控", "Reboot FCU");
            if (state.imuResult === "failed") return t("未完成", "Incomplete");
            return t("已连接", "Online");
        }

        function finish(success, message) {
            generation++;
            starting = outstanding = false;
            clearTimeout(timer);
            state.imuResult = state.calibrationResult = success ? "success" : "failed";
            state.calibrationStarted = false;
            state.calibrationStepCode = null;
            state.calibrationStatus = success ? "complete" : "failed";
            const mock = state.transportMode === "mock";
            state.calibrationResultMessage = success
                ? (mock ? t("模拟校准已完成", "Simulation complete")
                    : t("飞控已确认六面校准完成。请重启 Pixhawk 飞控，重新连接后再解锁。",
                        "Calibration confirmed. Reboot the Pixhawk and reconnect before arming."))
                : message || t("飞控未确认校准完成", "Calibration unconfirmed");
            if (success) {
                state.armFailure = "";
                state.calibrationProgress = 100;
                state.calibrationConfirmed = 6;
            }
            lock(false);
            render();
            toast(state.calibrationResultMessage);
        }

        function waitForFcu() {
            clearTimeout(timer);
            timedOut = false;
            state.calibrationStepCode = null;
            state.calibrationStatus = "waiting_fcu";
            render();
            timer = setTimeout(function () {
                if (!state.calibrationStarted || state.calibrationStepCode) return;
                timedOut = true;
                const message = t("等待飞控确认超时，请检查连接。校准尚未完成。",
                    "FCU confirmation timed out. Check the link. Calibration is incomplete.");
                if (!starting && lastSample?.active && lastSample.sessionId === session) {
                    state.calibrationStatus = "timeout";
                    render();
                    toast(message);
                } else finish(false, message);
            }, 15000);
        }

        function receive(sample) {
            if (state.transportMode !== "live" || !sample || !sample.status) return;
            lastSample = sample;
            if (starting) return;
            const id = sample.sessionId || "";
            const current = Number(sample.revision || 0);
            if (sample.status === "IDLE" && state.calibrationStarted && !id) {
                finish(false, t("飞控校准已中断，请重新检查。", "FCU calibration interrupted."));
            }
            if (session && id !== session && state.calibrationStarted && !sample.active) return;
            if (session === id && current <= revision) return;
            session = id;
            revision = current;
            if (sample.status === "IDLE") {
                if (state.imuResult === "success") state.armFailure = "";
                state.imuResult = null;
                return;
            }
            if (sample.mode !== "ACCEL") return;
            if (!sample.active) {
                const success = sample.status === "SUCCESS";
                if (!success && !["FAILED", "CANCELLED"].includes(sample.status)) return;
                state.imuResult = success ? "success" : "failed";
                if (!state.calibrationStarted) return;
                const detail = [sample.instructions, sample.lastAckResult].filter(Boolean);
                finish(success, t("飞控未完成校准。", "Calibration incomplete. ") + detail.join(" "));
                return;
            }

            // Reopen the actual in-progress session after a reload or reconnect.
            if (!state.calibrationStarted) {
                state.calibrationStarted = true;
                state.calibrationResult = state.imuResult = null;
                state.calibrationConfirmed = state.calibrationProgress = 0;
                lock(true);
                waitForFcu();
            }
            const code = sample.stepCode;
            if (sample.status === "AWAITING_POSITION" && Number.isInteger(code) && code >= 1 && code <= 6) {
                if (state.calibrationStepCode === code && state.calibrationStatus === "awaiting_position") return;
                clearTimeout(timer);
                outstanding = false;
                state.calibrationConfirmed = code - 1;
                state.calibrationProgress = (code - 1) * 100 / 6;
                state.calibrationStepCode = code;
                state.calibrationStatus = "awaiting_position";
                render();
            } else if (!timedOut && state.calibrationStatus !== "waiting_fcu") {
                waitForFcu();
            }
        }

        async function next() {
            if (state.calibrationResult) return close();
            if (outstanding || starting) return;
            const begin = !state.calibrationStarted;
            const code = state.calibrationStepCode;
            if (!begin && (state.calibrationStatus !== "awaiting_position" || !code)) return;
            const client = transport();
            if (!client) return toast(t("控制链路未连接", "Control link unavailable"));
            const token = ++generation;
            if (begin) {
                starting = true;
                state.calibrationStarted = true;
                state.imuResult = null;
                state.calibrationConfirmed = state.calibrationProgress = 0;
                lock(true);
            }
            outstanding = true;
            waitForFcu();
            try {
                const response = await (begin ? client.startImuCalibration("ACCEL")
                    : client.confirmImuCalibration(code, session));
                if (token !== generation) return;
                if (state.transportMode === "mock") {
                    starting = outstanding = false;
                    clearTimeout(timer);
                    if (code === 6) return finish(true);
                    state.calibrationConfirmed = begin ? 0 : code;
                    state.calibrationProgress = state.calibrationConfirmed * 100 / 6;
                    state.calibrationStepCode = state.calibrationConfirmed + 1;
                    state.calibrationStatus = "awaiting_position";
                    return render();
                }
                if (begin) {
                    starting = false;
                    session = response?.telemetry?.imuCalibration?.sessionId;
                    revision = -1;
                    if (!session) return finish(false, t("未收到校准会话，请检查板端版本。", "Missing calibration session."));
                    if (lastSample?.sessionId === session) receive(lastSample);
                }
                // Even the sixth HTTP 200 must wait for SUCCESS from this session.
            } catch (error) {
                if (token !== generation) return;
                const sample = error.payload?.imuCalibration;
                if (sample?.active) {
                    starting = outstanding = false;
                    revision = -1;
                    receive(sample);
                    toast(error.message);
                } else {
                    finish(false, error.message);
                }
            }
        }

        return { receive, next, finish, statusText };
    }
    window.MantaImuCalibration = { create };
})();
