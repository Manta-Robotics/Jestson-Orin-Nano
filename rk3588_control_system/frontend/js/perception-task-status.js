export const perceptionTargetNames = Object.freeze({ swimmer: '泳者', swim_cap: '泳帽', vessel: '船体', face: '人脸' });
export const perceptionTargetName = target => perceptionTargetNames[target] || '目标';

// A selection is a request, never evidence that a sensor loaded a model.
export function stereoTaskStatus(task, target) {
    const wanted = perceptionTargetName(target);
    if (!task || task.target_type !== target) return { phase: 'waiting', text: `已选${wanted} · 等待双目任务确认` };
    const state = task.state ?? task.status;
    if (state === 'error') return { phase: 'error', text: `双目${wanted}任务异常，请检查感知端` };
    const loaded = task.loaded;
    const matching = loaded?.target_type === target && loaded.state === 'ready' && ['awaiting_data', 'ready'].includes(state);
    if (matching && task.ready === true && task.position_ready === true)
        return { phase: 'ready', text: `双目已加载${wanted} · 位置就绪` };
    if (matching) return { phase: 'waiting', text: `双目已加载${wanted} · 等待有效位置` };
    const current = loaded?.state === 'ready' ? ` · 当前加载${perceptionTargetName(loaded.target_type)}` : '';
    return { phase: 'waiting', text: `${state === 'loading' ? '双目正在加载' : '等待双目加载'}${wanted}${current}` };
}

export function gimbalModelStatus(model, target) {
    const wanted = perceptionTargetName(target);
    if (!model || model.target_type !== target) return { phase: 'waiting', text: `已选${wanted} · 等待云台模型状态` };
    if (model.configured === false) return { phase: 'waiting', text: `${wanted}模型待配置` };
    if (model.state === 'ready' && model.loaded_target === target) return { phase: 'ready', text: `云台已加载${wanted}` };
    if (model.state === 'ready') return { phase: 'waiting', text: `已选${wanted} · 等待云台加载确认` };
    if (model.state === 'error') return { phase: 'error', text: `${wanted}模型加载异常` };
    if (model.state === 'loading' || model.state === 'starting') return { phase: 'waiting', text: `云台正在加载${wanted}` };
    if (model.configured !== true) return { phase: 'waiting', text: `已选${wanted} · 等待云台模型状态` };
    return { phase: 'waiting', text: `${wanted}模型已配置 · 待启动` };
}
