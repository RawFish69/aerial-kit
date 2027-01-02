import { clamp } from '../math/vec3';

/**
 * Pure Web Audio API procedural sound synthesizer (zero audio file downloads):
 * - Rotor / pusher harmonic buzz pitched directly to motor throttle
 * - Bandpass-filtered white noise wind rush scaled by airspeed
 * - Crisp gate-pass chime & wing stall warning pulse
 */
export class FlightAudioSynth {
  private ctx: AudioContext | null = null;
  private master: GainNode | null = null;
  private motorOsc1: OscillatorNode | null = null;
  private motorOsc2: OscillatorNode | null = null;
  private motorGain: GainNode | null = null;
  private windGain: GainNode | null = null;
  private windFilter: BiquadFilterNode | null = null;
  private enabled = false;
  private lastStallBeep = 0;

  isEnabled(): boolean {
    return this.enabled;
  }

  setEnabled(on: boolean): void {
    this.enabled = on;
    if (on) {
      this.ensureInit();
      if (this.ctx && this.ctx.state === 'suspended') {
        void this.ctx.resume();
      }
    }
    if (this.master && this.ctx) {
      this.master.gain.setTargetAtTime(on ? 0.22 : 0.0, this.ctx.currentTime, 0.04);
    }
  }

  private ensureInit(): void {
    if (this.ctx || typeof window === 'undefined') return;
    const AudioCtx = window.AudioContext || (window as unknown as { webkitAudioContext?: typeof AudioContext }).webkitAudioContext;
    if (!AudioCtx) return;

    const ctx = new AudioCtx();
    const master = ctx.createGain();
    master.gain.value = 0;
    master.connect(ctx.destination);

    // Dual detuned saw/triangle oscillators through lowpass -> prop buzz
    const motorFilter = ctx.createBiquadFilter();
    motorFilter.type = 'lowpass';
    motorFilter.frequency.value = 720;
    const motorGain = ctx.createGain();
    motorGain.gain.value = 0;
    motorFilter.connect(motorGain);
    motorGain.connect(master);

    const osc1 = ctx.createOscillator();
    osc1.type = 'sawtooth';
    osc1.frequency.value = 130;
    const osc2 = ctx.createOscillator();
    osc2.type = 'triangle';
    osc2.frequency.value = 264;
    osc1.connect(motorFilter);
    osc2.connect(motorFilter);
    osc1.start();
    osc2.start();

    // Procedural noise buffer -> bandpass -> airspeed wind rush
    const bufLen = ctx.sampleRate * 2;
    const noiseBuf = ctx.createBuffer(1, bufLen, ctx.sampleRate);
    const data = noiseBuf.getChannelData(0);
    for (let i = 0; i < bufLen; i++) data[i] = Math.random() * 2 - 1;
    const noise = ctx.createBufferSource();
    noise.buffer = noiseBuf;
    noise.loop = true;

    const windFilter = ctx.createBiquadFilter();
    windFilter.type = 'bandpass';
    windFilter.frequency.value = 450;
    windFilter.Q.value = 0.85;
    const windGain = ctx.createGain();
    windGain.gain.value = 0;
    noise.connect(windFilter);
    windFilter.connect(windGain);
    windGain.connect(master);
    noise.start();

    this.ctx = ctx;
    this.master = master;
    this.motorOsc1 = osc1;
    this.motorOsc2 = osc2;
    this.motorGain = motorGain;
    this.windGain = windGain;
    this.windFilter = windFilter;
  }

  update(params: {
    motorAvg: number;
    airspeed: number;
    isFixedWing: boolean;
    stalled: boolean;
    paused: boolean;
  }): void {
    if (!this.enabled || !this.ctx || !this.motorOsc1 || !this.motorOsc2 || !this.motorGain || !this.windGain || !this.windFilter) {
      return;
    }
    const now = this.ctx.currentTime;
    if (params.paused) {
      this.motorGain.gain.setTargetAtTime(0, now, 0.05);
      this.windGain.gain.setTargetAtTime(0, now, 0.05);
      return;
    }

    const m = clamp(params.motorAvg, 0, 1);
    const baseFreq = params.isFixedWing ? 115 + m * 240 : 155 + m * 360;
    this.motorOsc1.frequency.setTargetAtTime(baseFreq, now, 0.03);
    this.motorOsc2.frequency.setTargetAtTime(baseFreq * 1.99, now, 0.03);
    this.motorGain.gain.setTargetAtTime(0.05 + m * 0.22, now, 0.04);

    const windAmt = clamp((params.airspeed - 3) / 28, 0, 1);
    this.windFilter.frequency.setTargetAtTime(300 + windAmt * 1100, now, 0.06);
    this.windGain.gain.setTargetAtTime(windAmt * 0.28, now, 0.06);

    if (params.stalled && now - this.lastStallBeep > 0.35) {
      this.lastStallBeep = now;
      this.playTone(980, 0.09, 0.22);
    }
  }

  playGateChime(isLapComplete = false): void {
    if (!this.enabled || !this.ctx) return;
    this.playTone(isLapComplete ? 880 : 660, 0.11, 0.24);
    if (isLapComplete) {
      setTimeout(() => this.playTone(1174.66, 0.18, 0.26), 90);
    }
  }

  private playTone(freqHz: number, durS: number, volume: number): void {
    if (!this.ctx || !this.master) return;
    const now = this.ctx.currentTime;
    const osc = this.ctx.createOscillator();
    const g = this.ctx.createGain();
    osc.type = 'sine';
    osc.frequency.setValueAtTime(freqHz, now);
    g.gain.setValueAtTime(volume, now);
    g.gain.exponentialRampToValueAtTime(0.001, now + durS);
    osc.connect(g);
    g.connect(this.master);
    osc.start(now);
    osc.stop(now + durS + 0.02);
  }

  dispose(): void {
    if (this.ctx) {
      void this.ctx.close();
      this.ctx = null;
    }
  }
}
