export type EaseName =
  | 'none'
  | 'linear'
  | 'power1.out'
  | 'power2.out'
  | 'power2.inOut'
  | 'power3.out'
  | 'power3.inOut'
  | 'back.out';

export interface TweenVars {
  duration?: number;
  delay?: number;
  ease?: EaseName | string;
  onUpdate?: () => void;
  onComplete?: () => void;
  overwrite?: boolean | 'auto';
  [key: string]: unknown;
}

interface ActiveTween {
  target: Record<string, any>;
  startTime: number;
  duration: number;
  easeFn: (t: number) => number;
  props: Array<{ key: string; start: number; end: number }>;
  onUpdate?: () => void;
  onComplete?: () => void;
  killed: boolean;
}

const activeTweens: ActiveTween[] = [];
let rafRunning = false;

function getEaseFn(name?: string): (t: number) => number {
  switch (name) {
    case 'none':
    case 'linear':
      return (t) => t;
    case 'power1.out':
      return (t) => 1 - (1 - t) * (1 - t);
    case 'power2.inOut':
      return (t) => (t < 0.5 ? 2 * t * t : 1 - Math.pow(-2 * t + 2, 2) / 2);
    case 'power3.out':
      return (t) => 1 - Math.pow(1 - t, 3);
    case 'power3.inOut':
      return (t) => (t < 0.5 ? 4 * t * t * t : 1 - Math.pow(-2 * t + 2, 3) / 2);
    case 'back.out': {
      const c1 = 1.70158;
      const c3 = c1 + 1;
      return (t) => 1 + c3 * Math.pow(t - 1, 3) + c1 * Math.pow(t - 1, 2);
    }
    case 'power2.out':
    default:
      return (t) => 1 - Math.pow(1 - t, 2.4);
  }
}

function tickTweens() {
  const now = performance.now() / 1000;
  for (let i = activeTweens.length - 1; i >= 0; i--) {
    const tw = activeTweens[i];
    if (tw.killed) {
      activeTweens.splice(i, 1);
      continue;
    }
    if (now < tw.startTime) continue;

    // Lazy capture of start values at startTime for chained timelines
    if (tw.props.length === 0 && (tw as any)._rawVars) {
      const raw = (tw as any)._rawVars as TweenVars;
      for (const k of Object.keys(raw)) {
        if (
          k === 'duration' ||
          k === 'delay' ||
          k === 'ease' ||
          k === 'onUpdate' ||
          k === 'onComplete' ||
          k === 'overwrite'
        ) {
          continue;
        }
        const val = raw[k];
        if (typeof val === 'number' && typeof tw.target[k] === 'number') {
          tw.props.push({ key: k, start: tw.target[k], end: val });
        }
      }
      delete (tw as any)._rawVars;
    }

    const rawProgress =
      tw.duration <= 0 ? 1 : Math.min(1, (now - tw.startTime) / tw.duration);
    const eased = tw.easeFn(rawProgress);

    for (const p of tw.props) {
      tw.target[p.key] = p.start + (p.end - p.start) * eased;
    }

    if (tw.onUpdate) tw.onUpdate();

    if (rawProgress >= 1) {
      activeTweens.splice(i, 1);
      if (tw.onComplete) tw.onComplete();
    }
  }

  if (activeTweens.length > 0) {
    requestAnimationFrame(tickTweens);
  } else {
    rafRunning = false;
  }
}

function ensureTicker() {
  if (!rafRunning && typeof window !== 'undefined') {
    rafRunning = true;
    requestAnimationFrame(tickTweens);
  }
}

export const gsap = {
  to(target: Record<string, any> | null | undefined, vars: TweenVars) {
    if (!target) return;
    if (vars.overwrite !== false) {
      gsap.killTweensOf(target);
    }
    const now = performance.now() / 1000;
    const delay = typeof vars.delay === 'number' ? vars.delay : 0;
    const duration = typeof vars.duration === 'number' ? vars.duration : 0.8;

    const tw: ActiveTween & { _rawVars?: TweenVars } = {
      target,
      startTime: now + delay,
      duration,
      easeFn: getEaseFn(vars.ease),
      props: [],
      onUpdate: vars.onUpdate,
      onComplete: vars.onComplete,
      killed: false,
      _rawVars: vars,
    };

    if (delay === 0) {
      for (const k of Object.keys(vars)) {
        if (
          k === 'duration' ||
          k === 'delay' ||
          k === 'ease' ||
          k === 'onUpdate' ||
          k === 'onComplete' ||
          k === 'overwrite'
        ) {
          continue;
        }
        const val = vars[k];
        if (typeof val === 'number' && typeof target[k] === 'number') {
          tw.props.push({ key: k, start: target[k], end: val });
        }
      }
      delete tw._rawVars;
    }

    activeTweens.push(tw);
    ensureTicker();
    return tw;
  },

  killTweensOf(target: Record<string, any> | null | undefined) {
    if (!target) return;
    for (const tw of activeTweens) {
      if (tw.target === target) {
        tw.killed = true;
      }
    }
  },

  timeline() {
    let cursorDelay = 0;
    const api = {
      to(target: Record<string, any>, vars: TweenVars, offset = 0) {
        const d = typeof vars.duration === 'number' ? vars.duration : 0.7;
        const startAt = Math.max(0, cursorDelay + offset);
        gsap.to(target, { ...vars, delay: startAt, overwrite: false });
        cursorDelay = startAt + d;
        return api;
      },
    };
    return api;
  },
};

if (typeof window !== 'undefined') {
  (window as any).gsap = gsap;
}
