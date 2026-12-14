import type { BodySpecies, GameSettings } from './types';

type SfxKey =
  | 'possess'
  | 'exit'
  | 'step_fox'
  | 'step_human'
  | 'step_stoneback'
  | 'fox_ability'
  | 'rune_gate'
  | 'smash'
  | 'awakening'
  | 'ui_click';

const SFX_URLS: Record<SfxKey, string> = {
  possess: 'assets/audio/sfx_possess.wav',
  exit: 'assets/audio/sfx_exit.wav',
  step_fox: 'assets/audio/sfx_step_fox.wav',
  step_human: 'assets/audio/sfx_step_human.wav',
  step_stoneback: 'assets/audio/sfx_step_stoneback.wav',
  fox_ability: 'assets/audio/sfx_fox_ability.wav',
  rune_gate: 'assets/audio/sfx_rune_gate.wav',
  smash: 'assets/audio/sfx_smash.wav',
  awakening: 'assets/audio/sfx_awakening.wav',
  ui_click: 'assets/audio/sfx_ui_click.wav',
};

export class AudioSystem {
  private ctx: AudioContext | null = null;
  private masterGain: GainNode | null = null;
  private sfxGain: GainNode | null = null;
  private ambGain: GainNode | null = null;
  private buffers = new Map<string, AudioBuffer>();
  private ambSource: AudioBufferSourceNode | null = null;
  private bgmEl: HTMLAudioElement | null = null;
  private unlocked = false;
  private loadingStarted = false;
  private settings: GameSettings;

  constructor(settings: GameSettings) {
    this.settings = { ...settings };
  }

  public unlock(): void {
    if (this.unlocked) {
      if (this.ctx && this.ctx.state === 'suspended') {
        void this.ctx.resume();
      }
      if (this.bgmEl && this.bgmEl.paused && !this.settings.muted) {
        void this.bgmEl.play().catch(() => {});
      }
      return;
    }

    try {
      const AC = window.AudioContext || (window as unknown as { webkitAudioContext: typeof AudioContext }).webkitAudioContext;
      this.ctx = new AC();
      this.masterGain = this.ctx.createGain();
      this.sfxGain = this.ctx.createGain();
      this.ambGain = this.ctx.createGain();

      this.sfxGain.connect(this.masterGain);
      this.ambGain.connect(this.masterGain);
      this.masterGain.connect(this.ctx.destination);
      this.unlocked = true;
      this.applySettings(this.settings);

      if (!this.loadingStarted) {
        this.loadingStarted = true;
        void this.preloadAll();
      }

      // Start orchestral valley background music
      this.bgmEl = new Audio('assets/audio/bgm_valley.mp3');
      this.bgmEl.loop = true;
      this.bgmEl.volume = this.computeMusicVol();
      void this.bgmEl.play().catch(() => {});
    } catch {
      // Headless or audio-restricted environment
    }
  }

  private async preloadAll(): Promise<void> {
    if (!this.ctx) return;
    const entries: Array<[string, string]> = [
      ...Object.entries(SFX_URLS),
      ['amb_forest', 'assets/audio/amb_forest.wav'],
    ];

    await Promise.all(
      entries.map(async ([key, url]) => {
        try {
          const resp = await fetch(url);
          if (!resp.ok) return;
          const arr = await resp.arrayBuffer();
          if (!this.ctx) return;
          const decoded = await this.ctx.decodeAudioData(arr);
          this.buffers.set(key, decoded);
          if (key === 'amb_forest') {
            this.startAmbienceLoop();
          }
        } catch {
          // Ignore individual audio load failure
        }
      })
    );
  }

  private startAmbienceLoop(): void {
    if (!this.ctx || !this.ambGain || this.ambSource) return;
    const buf = this.buffers.get('amb_forest');
    if (!buf) return;
    const src = this.ctx.createBufferSource();
    src.buffer = buf;
    src.loop = true;
    src.connect(this.ambGain);
    src.start(0);
    this.ambSource = src;
  }

  private computeMusicVol(): number {
    if (this.settings.muted) return 0;
    return Math.max(0, Math.min(1, this.settings.masterVolume * this.settings.musicVolume * 0.55));
  }

  public applySettings(settings: GameSettings): void {
    this.settings = { ...settings };
    const m = settings.muted ? 0 : settings.masterVolume;
    if (this.masterGain && this.ctx) {
      this.masterGain.gain.setTargetAtTime(m, this.ctx.currentTime, 0.04);
    }
    if (this.sfxGain && this.ctx) {
      this.sfxGain.gain.setTargetAtTime(settings.sfxVolume, this.ctx.currentTime, 0.04);
    }
    if (this.ambGain && this.ctx) {
      this.ambGain.gain.setTargetAtTime(settings.sfxVolume * 0.42, this.ctx.currentTime, 0.04);
    }
    if (this.bgmEl) {
      this.bgmEl.volume = this.computeMusicVol();
    }
  }

  public play(key: SfxKey, volume = 1.0, playbackRate = 1.0): void {
    if (!this.ctx || !this.sfxGain || this.settings.muted) return;
    const buf = this.buffers.get(key);
    if (!buf) return;
    try {
      const src = this.ctx.createBufferSource();
      src.buffer = buf;
      src.playbackRate.value = playbackRate;
      const gain = this.ctx.createGain();
      gain.gain.value = volume;
      src.connect(gain);
      gain.connect(this.sfxGain);
      src.start(0);
    } catch {
      // Ignore
    }
  }

  public playFootstep(body: BodySpecies, sprinting: boolean): void {
    if (body === 'echo') return;
    const jitter = 0.92 + Math.random() * 0.16;
    if (body === 'fox') {
      this.play('step_fox', sprinting ? 0.52 : 0.36, jitter * (sprinting ? 1.12 : 1.0));
    } else if (body === 'human') {
      this.play('step_human', sprinting ? 0.62 : 0.45, jitter);
    } else if (body === 'stoneback') {
      this.play('step_stoneback', sprinting ? 0.95 : 0.78, jitter * 0.95);
    }
  }
}
