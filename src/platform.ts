import type { BodySpecies, GameSettings, MissionStage, SaveData } from './types';

const SAVE_KEY = 'vessel_save_v1';
const SETTINGS_KEY = 'vessel_settings_v1';

const memStore = new Map<string, unknown>();

export const DEFAULT_SETTINGS: GameSettings = {
  masterVolume: 0.85,
  musicVolume: 0.55,
  sfxVolume: 0.85,
  sensitivity: 1.0,
  invertY: false,
  muted: false,
};

export const DEFAULT_POSITIONS: Record<BodySpecies, { x: number; y: number; z: number }> = {
  echo: { x: 0, y: 1.8, z: 42 },
  fox: { x: 2.5, y: 0, z: 25 },
  human: { x: 14, y: 0, z: -15 },
  stoneback: { x: -3, y: 0, z: -38 },
};

export function createDefaultSave(): SaveData {
  return {
    schemaVersion: 1,
    stage: 1,
    activeBody: 'echo',
    gateOpen: false,
    wallShattered: false,
    foxPassedTunnel: false,
    elapsedTime: 0,
    possessionsCount: 0,
    positions: {
      echo: { ...DEFAULT_POSITIONS.echo },
      fox: { ...DEFAULT_POSITIONS.fox },
      human: { ...DEFAULT_POSITIONS.human },
      stoneback: { ...DEFAULT_POSITIONS.stoneback },
    },
  };
}

async function storageGet<T>(key: string): Promise<T | null> {
  const pf = window.pillowfort?.storage;
  if (pf) {
    try {
      const val = await Promise.race([
        pf.get<T>(key, undefined),
        new Promise<null>((resolve) => setTimeout(() => resolve(null), 900)),
      ]);
      return val ?? null;
    } catch {
      return null;
    }
  }
  try {
    const raw = window.localStorage.getItem(key);
    if (raw) return JSON.parse(raw) as T;
  } catch {
    // Sandboxed iframe fallback
  }
  return (memStore.get(key) as T | undefined) ?? null;
}

async function storageSet<T>(key: string, value: T): Promise<void> {
  memStore.set(key, value);
  const pf = window.pillowfort?.storage;
  if (pf) {
    try {
      await pf.set(key, value);
      return;
    } catch {
      return;
    }
  }
  try {
    window.localStorage.setItem(key, JSON.stringify(value));
  } catch {
    // Ignore in sandboxed iframe
  }
}

async function storageDelete(key: string): Promise<void> {
  memStore.delete(key);
  const pf = window.pillowfort?.storage;
  if (pf) {
    try {
      await pf.delete(key);
      return;
    } catch {
      return;
    }
  }
  try {
    window.localStorage.removeItem(key);
  } catch {
    // Ignore
  }
}

export async function loadSettings(): Promise<GameSettings> {
  const raw = await storageGet<Partial<GameSettings>>(SETTINGS_KEY);
  if (!raw || typeof raw !== 'object') return { ...DEFAULT_SETTINGS };
  return {
    masterVolume: Number.isFinite(raw.masterVolume) ? Number(raw.masterVolume) : DEFAULT_SETTINGS.masterVolume,
    musicVolume: Number.isFinite(raw.musicVolume) ? Number(raw.musicVolume) : DEFAULT_SETTINGS.musicVolume,
    sfxVolume: Number.isFinite(raw.sfxVolume) ? Number(raw.sfxVolume) : DEFAULT_SETTINGS.sfxVolume,
    sensitivity: Number.isFinite(raw.sensitivity) ? Number(raw.sensitivity) : DEFAULT_SETTINGS.sensitivity,
    invertY: Boolean(raw.invertY),
    muted: Boolean(raw.muted),
  };
}

export async function saveSettings(settings: GameSettings): Promise<void> {
  await storageSet(SETTINGS_KEY, settings);
}

export async function loadSave(): Promise<SaveData | null> {
  const raw = await storageGet<Partial<SaveData>>(SAVE_KEY);
  if (!raw || typeof raw !== 'object') return null;
  const def = createDefaultSave();
  const stageNum = Number(raw.stage);
  const stage: MissionStage =
    stageNum >= 1 && stageNum <= 4 ? (stageNum as MissionStage) : 1;
  const activeBody: BodySpecies =
    raw.activeBody === 'echo' || raw.activeBody === 'fox' || raw.activeBody === 'human' || raw.activeBody === 'stoneback'
      ? raw.activeBody
      : 'echo';

  const pos = raw.positions ?? ({} as SaveData['positions']);
  const safePos = (species: BodySpecies) => {
    const p = pos[species];
    const d = DEFAULT_POSITIONS[species];
    return {
      x: p && Number.isFinite(p.x) ? p.x : d.x,
      y: p && Number.isFinite(p.y) ? p.y : d.y,
      z: p && Number.isFinite(p.z) ? p.z : d.z,
    };
  };

  return {
    ...def,
    stage,
    activeBody,
    gateOpen: Boolean(raw.gateOpen),
    wallShattered: Boolean(raw.wallShattered),
    foxPassedTunnel: Boolean(raw.foxPassedTunnel),
    elapsedTime: Number.isFinite(raw.elapsedTime) ? Number(raw.elapsedTime) : 0,
    possessionsCount: Number.isFinite(raw.possessionsCount) ? Number(raw.possessionsCount) : 0,
    positions: {
      echo: safePos('echo'),
      fox: safePos('fox'),
      human: safePos('human'),
      stoneback: safePos('stoneback'),
    },
  };
}

export async function writeSave(data: SaveData): Promise<void> {
  await storageSet(SAVE_KEY, data);
}

export async function clearSave(): Promise<void> {
  await storageDelete(SAVE_KEY);
}

export function registerAutoSave(getSnapshot: () => SaveData | null): () => void {
  const pf = window.pillowfort?.storage;
  if (pf?.onAutoSave) {
    return pf.onAutoSave(
      () => {
        const snap = getSnapshot();
        if (!snap) return;
        return { [SAVE_KEY]: snap };
      },
      { intervalMs: 12000 }
    );
  }
  return () => {};
}

export function setTouchGamepadControls(
  active: boolean,
  onLook?: (dx: number, dy: number) => void
): void {
  if (!active) {
    window.pillowfort?.gamepad?.setControls(null);
    return;
  }
  window.pillowfort?.gamepad?.setControls({
    dpad: 'wasd',
    a: { label: 'Jump', key: 'Space' },
    b: { label: 'Possess', key: 'E' },
    x: { label: 'Ability', key: 'F' },
    y: { label: 'Exit', key: 'Q' },
    look: onLook,
    zoom: true,
  });
}
