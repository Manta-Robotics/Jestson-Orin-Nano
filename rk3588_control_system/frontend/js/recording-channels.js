(function (window) {
    "use strict";

    function clock(ms) {
        var seconds = Math.floor(Math.max(0, ms) / 1000);
        return String(Math.floor(seconds / 60)).padStart(2, "0") + ":" + String(seconds % 60).padStart(2, "0");
    }

    // Only a confirmed board snapshot may enable independent recording. Never
    // emulate it with a legacy start, which would start every camera.
    function create(options) {
        var buttons = Array.from(document.querySelectorAll("[data-record-source]"));
        var t = options.localize;
        var snapshot, received, timer, instance, revision = -1;
        var retired = new Set(), pending = new Set(), lastError;
        function get(source) {
            var a8 = source === "gimbal";
            var channel = snapshot?.channels?.[source];
            var legacy = snapshot && !snapshot.channels && a8;
            var item = channel || (legacy && snapshot) || {};
            var phase = item.phase;
            var tf = a8 && snapshot?.camera?.enabled && snapshot.camera.recording;
            var stop = Boolean(item.desired || item.active || tf || ["starting", "recovering", "recording"].includes(phase));
            var saving = phase === "finalizing" || phase === "stopping";
            var enabled = Boolean(options.available() && !pending.has(source) && !saving &&
                (stop || (channel && ["idle", "ready", "failed"].includes(phase))));
            return { item, phase, enabled, legacy, stop, tf, saving };
        }

        function render() {
            var ticking = false;
            buttons.forEach(function (button) {
                var source = button.dataset.recordSource;
                var { item, phase, stop, tf, saving, enabled, legacy } = get(source);
                var status = t("录像", "Record"), color = "idle";
                var label = button.querySelector("span"), detail = button.querySelector("small");
                var name = source === "gimbal" ? (legacy && stop ? t("全部", "All") : "A8") :
                    t("双目 ", "Cam ") + button.dataset.index;
                if (!snapshot) status = t("待连接", "Offline");
                else if (pending.has(source)) { status = t("处理中", "Pending"); color = "busy"; }
                else if (saving) { status = t("保存中", "Saving"); color = "busy"; }
                else if (legacy && stop) { status = t("全部停止", "Stop all"); color = "recording"; }
                else if (!snapshot.channels?.[source]) status = t("不支持", "Unavailable");
                else if (phase === "recording") {
                    var elapsed = Number(item.elapsed_ms ?? item.current?.elapsedMs ?? 0);
                    status = clock(elapsed + Date.now() - received);
                    color = "recording";
                    ticking = true;
                } else if (phase === "starting") { status = t("启动中", "Starting"); color = "busy"; }
                else if (phase === "recovering") { status = t("恢复中", "Retrying"); color = "busy"; }
                else if (tf) { status = t("停止 TF", "Stop TF"); color = "recording"; }
                else if (stop) { status = t("停止", "Stop"); color = "recording"; }
                else if (phase === "failed" || item.error) { status = t("失败·重试", "Retry"); color = "failed"; }
                else if (!options.available()) status = t("只读", "View only");
                var action = stop ? t("停止录像", "Stop recording") : t("开始录像", "Start recording");
                var title = name + " · " + (enabled ? action : status);
                if (snapshot && !options.available()) title += t(" · 请先在控制页获取控制权", " · Obtain control on the main page");
                if (item.error) title += " · " + (item.error.message || item.error);
                // The in-picture badge describes A8 only, including an unconfirmed TF stop.
                if (source === "gimbal" && options.overlay) {
                    var camera = snapshot?.camera;
                    var tfState = camera?.enabled ? (tf ? " · TF ✓" : t(" · TF 未就绪", " · TF unavailable")) : "";
                    var badge = (legacy ? t("录像", "REC") : "A8") + " " + status + tfState;
                    options.overlay.hidden = !(stop || saving);
                    if (!options.overlay.hidden && options.overlay.textContent !== badge) options.overlay.textContent = badge;
                }
                if (label.textContent === name && detail.textContent === status && button.title === title &&
                    button.disabled === !enabled && button.dataset.recordingPhase === (phase || "offline")) return;
                label.textContent = name;
                button.disabled = !enabled;
                button.dataset.status = color;
                button.dataset.recordingPhase = phase || "offline";
                button.title = title;
                button.setAttribute("aria-label", title);
                button.setAttribute("aria-pressed", String(stop));
                detail.textContent = status;
            });
            if (ticking && !timer) timer = setTimeout(function () { timer = null; render(); }, 1000);
            if (!ticking && timer) { clearTimeout(timer); timer = null; }
        }

        function accept(payload) {
            if (!payload) return false;
            if (payload.instanceId && payload.instanceId !== instance) {
                if (retired.has(payload.instanceId)) return false;
                if (instance) retired.add(instance);
                instance = payload.instanceId;
                revision = -1;
            }
            if (payload.revision < revision) return false;
            if (payload.revision !== undefined) revision = payload.revision;
            var error = payload.error || (payload.camera?.enabled && payload.camera.error);
            if (error && error !== lastError) options.notify?.(error.message || String(error));
            lastError = error;
            snapshot = payload;
            received = Date.now();
            render();
            return true;
        }

        async function set(source, start) {
            var { stop, enabled, legacy } = get(source);
            if (!enabled || start === stop) return;
            pending.add(source);
            render();
            try {
                // Legacy stop is explicitly labelled "Stop all" and must have no source.
                await options.send(start ? "recordStart" : "recordStop", legacy ? {} : { source });
            } catch (error) {
                options.notify(error.message || t("录像指令失败", "Recording command failed"));
            } finally {
                pending.delete(source);
                render();
            }
        }

        buttons.forEach(function (button) {
            // Main console retains its existing A8 shortcut.
            if (button.dataset.gimbalAction === "record") return;
            button.addEventListener("click", function () {
                var source = button.dataset.recordSource;
                set(source, !get(source).stop);
            });
        });
        render();
        return { accept, render, set, disconnect: function () { snapshot = null; render(); } };
    }
    window.MantaRecordingChannels = { create };
})(window);
