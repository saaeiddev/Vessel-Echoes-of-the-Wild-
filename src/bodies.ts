import * as THREE from 'three';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';
import type { BodyConfig, BodySpecies } from './types';

export const BODY_CONFIGS: Record<BodySpecies, BodyConfig> = {
  echo: {
    id: 'echo',
    name: 'The Echo',
    speciesTag: 'Spiritual Form',
    moveSpeed: 7.2,
    sprintSpeed: 11.2,
    accel: 18,
    turnSpeed: 12,
    jumpVelocity: 6.5,
    gravity: 11,
    radius: 0.42,
    height: 1.45,
    canFloat: true,
    cameraDistance: 4.8,
    cameraMinDist: 2.8,
    cameraMaxDist: 8.0,
    cameraHeight: 1.5,
    cameraFov: 60,
    stepInterval: 0.5,
    abilityName: 'Spirit Pulse',
    abilityDesc: 'Sense nearby living vessels',
    abilityCooldown: 2.5,
    iconSvg: `<svg viewBox="0 0 32 32"><polygon points="16,3 25,16 16,29 7,16"/><circle cx="16" cy="16" r="4" fill="currentColor"/></svg>`,
  },
  fox: {
    id: 'fox',
    name: 'Wild Fox',
    speciesTag: 'Agile Animal Vessel',
    moveSpeed: 8.6,
    sprintSpeed: 13.8,
    accel: 26,
    turnSpeed: 14,
    jumpVelocity: 9.8,
    gravity: 21,
    radius: 0.36,
    height: 0.85,
    canFloat: false,
    cameraDistance: 4.4,
    cameraMinDist: 2.6,
    cameraMaxDist: 7.5,
    cameraHeight: 1.15,
    cameraFov: 64,
    stepInterval: 0.24,
    abilityName: 'Scent Vision & Dash',
    abilityDesc: 'Reveal hidden trails & lunge forward',
    abilityCooldown: 2.2,
    iconSvg: `<svg viewBox="0 0 32 32"><path d="M6 7 L12 13 L20 13 L26 7 L24 20 L16 26 L8 20 Z"/><circle cx="12" cy="18" r="1.2" fill="currentColor"/><circle cx="20" cy="18" r="1.2" fill="currentColor"/></svg>`,
  },
  human: {
    id: 'human',
    name: 'Human Scout',
    speciesTag: 'Explorer Vessel',
    moveSpeed: 5.4,
    sprintSpeed: 8.6,
    accel: 16,
    turnSpeed: 10,
    jumpVelocity: 7.8,
    gravity: 20,
    radius: 0.44,
    height: 1.8,
    canFloat: false,
    cameraDistance: 5.8,
    cameraMinDist: 3.4,
    cameraMaxDist: 9.5,
    cameraHeight: 1.75,
    cameraFov: 58,
    stepInterval: 0.38,
    abilityName: 'Ancient Resonance',
    abilityDesc: 'Operate runes, switches & mechanisms',
    abilityCooldown: 1.2,
    iconSvg: `<svg viewBox="0 0 32 32"><circle cx="16" cy="8" r="4"/><path d="M9 28 L11 16 L21 16 L23 28"/><line x1="11" y1="18" x2="6" y2="24"/><line x1="21" y1="18" x2="26" y2="24"/></svg>`,
  },
  stoneback: {
    id: 'stoneback',
    name: 'Ancient Stoneback',
    speciesTag: 'Mythical Guardian Vessel',
    moveSpeed: 3.9,
    sprintSpeed: 5.8,
    accel: 7.5,
    turnSpeed: 4.5,
    jumpVelocity: 5.4,
    gravity: 24,
    radius: 1.05,
    height: 2.45,
    canFloat: false,
    cameraDistance: 8.8,
    cameraMinDist: 5.5,
    cameraMaxDist: 13.5,
    cameraHeight: 2.55,
    cameraFov: 62,
    stepInterval: 0.56,
    abilityName: 'Seismic Smash',
    abilityDesc: 'Shatter cracked stone & shake the earth',
    abilityCooldown: 1.8,
    iconSvg: `<svg viewBox="0 0 32 32"><polygon points="6,24 9,10 16,6 23,10 26,24"/><path d="M12 16 L16 12 L20 16 L16 21 Z" fill="currentColor"/></svg>`,
  },
};

export interface HostJoints {
  body?: THREE.Object3D;
  hips?: THREE.Object3D;
  torso?: THREE.Object3D;
  head?: THREE.Object3D;
  tail?: THREE.Object3D;
  ear_l?: THREE.Object3D;
  ear_r?: THREE.Object3D;
  leg_fl?: THREE.Object3D;
  leg_fr?: THREE.Object3D;
  leg_bl?: THREE.Object3D;
  leg_br?: THREE.Object3D;
  arm_l?: THREE.Object3D;
  arm_r?: THREE.Object3D;
  leg_l?: THREE.Object3D;
  leg_r?: THREE.Object3D;
  eye_l?: THREE.Object3D;
  eye_r?: THREE.Object3D;
  rune_plates?: THREE.Object3D;
}

/**
 * The Echo: luminous floating spiritual consciousness with organic pulsing core,
 * orbiting rings, point light, and streaming particle trail.
 */
export class EchoVisual {
  public readonly group = new THREE.Group();
  private core: THREE.Mesh;
  private outerShell: THREE.Mesh;
  private ring1: THREE.Mesh;
  private ring2: THREE.Mesh;
  private light: THREE.PointLight;
  private trailPoints: THREE.Points;
  private trailPositions: Float32Array;
  private trailCount = 26;
  private history: THREE.Vector3[] = [];
  private time = 0;

  constructor(scene: THREE.Scene) {
    // Inner glowing organic wisp core
    const coreGeo = new THREE.IcosahedronGeometry(0.28, 3);
    const coreMat = new THREE.MeshStandardMaterial({
      color: 0xb6fff6,
      emissive: 0x5ef2df,
      emissiveIntensity: 2.2,
      roughness: 0.15,
      metalness: 0.1,
    });
    this.core = new THREE.Mesh(coreGeo, coreMat);
    this.group.add(this.core);

    // Soft translucent ethereal halo shell
    const shellGeo = new THREE.SphereGeometry(0.48, 16, 12);
    const shellMat = new THREE.MeshBasicMaterial({
      color: 0x62f7e4,
      transparent: true,
      opacity: 0.24,
      blending: THREE.AdditiveBlending,
      depthWrite: false,
    });
    this.outerShell = new THREE.Mesh(shellGeo, shellMat);
    this.group.add(this.outerShell);

    // Two graceful orbiting energy ribbons
    const ringGeo = new THREE.TorusGeometry(0.56, 0.018, 8, 32);
    const ringMat = new THREE.MeshBasicMaterial({
      color: 0xf7e39c,
      transparent: true,
      opacity: 0.65,
      blending: THREE.AdditiveBlending,
      depthWrite: false,
    });
    this.ring1 = new THREE.Mesh(ringGeo, ringMat);
    this.ring2 = new THREE.Mesh(ringGeo, ringMat.clone());
    this.ring2.scale.setScalar(0.82);
    this.group.add(this.ring1, this.ring2);

    this.light = new THREE.PointLight(0x66f5e3, 3.2, 10, 1.6);
    this.group.add(this.light);

    // Particle trail in world space
    this.trailPositions = new Float32Array(this.trailCount * 3);
    for (let i = 0; i < this.trailCount; i++) {
      this.history.push(new THREE.Vector3(0, 2, 42));
    }
    const tGeo = new THREE.BufferGeometry();
    tGeo.setAttribute('position', new THREE.BufferAttribute(this.trailPositions, 3));
    const tMat = new THREE.PointsMaterial({
      color: 0x80ffee,
      size: 0.22,
      transparent: true,
      opacity: 0.72,
      blending: THREE.AdditiveBlending,
      depthWrite: false,
    });
    this.trailPoints = new THREE.Points(tGeo, tMat);
    this.trailPoints.frustumCulled = false;

    scene.add(this.group);
    scene.add(this.trailPoints);
  }

  public setVisible(visible: boolean): void {
    this.group.visible = visible;
    this.trailPoints.visible = visible;
  }

  public snapTrail(pos: THREE.Vector3): void {
    for (let i = 0; i < this.trailCount; i++) {
      this.history[i].copy(pos);
    }
  }

  public update(dt: number, worldPos: THREE.Vector3, intensity = 1.0): void {
    this.time += dt;
    this.group.position.copy(worldPos);
    const bob = Math.sin(this.time * 3.1) * 0.11;
    this.core.position.y = bob;
    this.outerShell.position.y = bob;
    this.ring1.position.y = bob;
    this.ring2.position.y = bob;

    const pulse = (1.0 + Math.sin(this.time * 4.5) * 0.08) * intensity;
    this.core.scale.setScalar(pulse);
    this.outerShell.scale.setScalar(pulse * 1.05);
    this.ring1.rotation.set(this.time * 1.4, this.time * 1.9, 0.4);
    this.ring2.rotation.set(-this.time * 1.7, this.time * 1.2, 1.2);
    this.light.intensity = 3.2 * intensity;

    // Update trailing particles
    for (let i = this.trailCount - 1; i > 0; i--) {
      this.history[i].lerp(this.history[i - 1], Math.min(1, dt * 16));
    }
    this.history[0].set(worldPos.x, worldPos.y + bob, worldPos.z);

    for (let i = 0; i < this.trailCount; i++) {
      const p = this.history[i];
      const swirl = (i / this.trailCount) * 0.22;
      this.trailPositions[i * 3] = p.x + Math.sin(this.time * 4 + i * 0.7) * swirl;
      this.trailPositions[i * 3 + 1] = p.y + Math.cos(this.time * 3.5 + i * 0.6) * swirl * 0.5;
      this.trailPositions[i * 3 + 2] = p.z + Math.cos(this.time * 4 + i * 0.7) * swirl;
    }
    this.trailPoints.geometry.attributes.position.needsUpdate = true;
  }
}

/**
 * Living host entity (Fox, Human Scout, Stoneback, or future species).
 * Persists in the world when unpossessed and runs autonomous idle/patrol AI.
 */
export class HostEntity {
  public readonly species: Exclude<BodySpecies, 'echo'>;
  public readonly config: BodyConfig;
  public readonly root = new THREE.Group();
  public readonly position = new THREE.Vector3();
  public readonly velocity = new THREE.Vector3();
  public yaw = 0;
  public grounded = true;
  public isPossessed = false;

  // Animation state
  private joints: HostJoints = {};
  private animPhase = 0;
  private idleTime = 0;
  private abilityTimer = 0;
  private landSquash = 0;
  private eyeGlowTimer = 0;
  private eyeMaterials: THREE.MeshStandardMaterial[] = [];

  // Target selection halo ring (visible when in range & targeted)
  private targetRing: THREE.Mesh;
  private auraLight: THREE.PointLight;

  // Autonomous AI patrol state
  private homePos = new THREE.Vector3();
  private patrolTarget = new THREE.Vector3();
  private patrolWait = 1.5;

  constructor(species: Exclude<BodySpecies, 'echo'>, spawnPos: THREE.Vector3) {
    this.species = species;
    this.config = BODY_CONFIGS[species];
    this.position.copy(spawnPos);
    this.homePos.copy(spawnPos);
    this.patrolTarget.copy(spawnPos);
    this.root.position.copy(spawnPos);

    // Subtle targeting ring under host feet
    const ringRadius = this.config.radius * 1.55 + 0.35;
    const ringGeo = new THREE.RingGeometry(ringRadius * 0.82, ringRadius, 32);
    ringGeo.rotateX(-Math.PI / 2);
    const ringMat = new THREE.MeshBasicMaterial({
      color: 0x5ef2df,
      transparent: true,
      opacity: 0.0,
      side: THREE.DoubleSide,
      blending: THREE.AdditiveBlending,
      depthWrite: false,
    });
    this.targetRing = new THREE.Mesh(ringGeo, ringMat);
    this.targetRing.position.y = 0.08;
    this.root.add(this.targetRing);

    this.auraLight = new THREE.PointLight(0x5ef2df, 0, 7, 1.8);
    this.auraLight.position.y = this.config.height * 0.65;
    this.root.add(this.auraLight);
  }

  public async loadModel(loader: GLTFLoader): Promise<void> {
    const fileMap: Record<Exclude<BodySpecies, 'echo'>, string> = {
      fox: 'assets/models/fox.glb',
      human: 'assets/models/human_scout.glb',
      stoneback: 'assets/models/stoneback.glb',
    };
    const gltf = await loader.loadAsync(fileMap[this.species]);
    const model = gltf.scene;

    // Ground strictly to y=0 via Box3
    const box = new THREE.Box3().setFromObject(model);
    if (Number.isFinite(box.min.y)) {
      model.position.y -= box.min.y;
    }

    model.traverse((child) => {
      if ((child as THREE.Mesh).isMesh) {
        const mesh = child as THREE.Mesh;
        mesh.castShadow = true;
        mesh.receiveShadow = true;
        if (mesh.name === 'eye_l' || mesh.name === 'eye_r') {
          if (mesh.material && (mesh.material as THREE.MeshStandardMaterial).isMeshStandardMaterial) {
            const cloned = (mesh.material as THREE.MeshStandardMaterial).clone();
            mesh.material = cloned;
            this.eyeMaterials.push(cloned);
          }
        }
      }
      // Capture named articulated joints
      const name = child.name as keyof HostJoints;
      if (
        name === 'body' || name === 'hips' || name === 'torso' || name === 'head' ||
        name === 'tail' || name === 'ear_l' || name === 'ear_r' ||
        name === 'leg_fl' || name === 'leg_fr' || name === 'leg_bl' || name === 'leg_br' ||
        name === 'arm_l' || name === 'arm_r' || name === 'leg_l' || name === 'leg_r' ||
        name === 'eye_l' || name === 'eye_r' || name === 'rune_plates'
      ) {
        this.joints[name] = child;
      }
    });

    this.root.add(model);
  }

  public setHome(pos: THREE.Vector3): void {
    this.homePos.copy(pos);
    this.patrolTarget.copy(pos);
  }

  public triggerEyeGlow(duration = 2.2): void {
    this.eyeGlowTimer = duration;
  }

  public triggerAbilityAnim(duration = 0.75): void {
    this.abilityTimer = duration;
  }

  public triggerLanding(): void {
    this.landSquash = 1.0;
  }

  public setTargeted(targeted: boolean, dt: number): void {
    const mat = this.targetRing.material as THREE.MeshBasicMaterial;
    const targetOpacity = targeted ? 0.78 : 0.0;
    mat.opacity += (targetOpacity - mat.opacity) * Math.min(1, dt * 10);
    if (targeted) {
      this.targetRing.rotation.z += dt * 1.4;
      const s = 1.0 + Math.sin(this.idleTime * 5) * 0.06;
      this.targetRing.scale.setScalar(s);
    }
  }

  public updateAutonomousAI(
    dt: number,
    getTerrainHeight: (x: number, z: number) => number,
    resolveCollision: (pos: THREE.Vector3, r: number, h: number, canFloat: boolean, isEcho: boolean) => void
  ): void {
    if (this.isPossessed) return;

    this.patrolWait -= dt;
    const dx = this.patrolTarget.x - this.position.x;
    const dz = this.patrolTarget.z - this.position.z;
    const dist = Math.hypot(dx, dz);

    if (dist > 0.35 && this.patrolWait <= 0) {
      const patrolSpeed = this.species === 'fox' ? 1.8 : this.species === 'human' ? 1.15 : 0.75;
      const dirX = dx / dist;
      const dirZ = dz / dist;
      this.velocity.x = dirX * patrolSpeed;
      this.velocity.z = dirZ * patrolSpeed;
      this.position.x += this.velocity.x * dt;
      this.position.z += this.velocity.z * dt;
      resolveCollision(this.position, this.config.radius, this.config.height, false, false);
      this.position.y = getTerrainHeight(this.position.x, this.position.z);

      // Face movement direction (-Z forward)
      const targetYaw = Math.atan2(-dirX, -dirZ);
      let diff = targetYaw - this.yaw;
      while (diff > Math.PI) diff -= Math.PI * 2;
      while (diff < -Math.PI) diff += Math.PI * 2;
      this.yaw += diff * Math.min(1, dt * 5);
    } else {
      this.velocity.x *= 0.85;
      this.velocity.z *= 0.85;
      this.position.y = getTerrainHeight(this.position.x, this.position.z);
      if (this.patrolWait <= 0) {
        // Pick a gentle wander point near homePos
        const wanderR = this.species === 'fox' ? 4.2 : this.species === 'human' ? 2.8 : 2.2;
        const ang = Math.random() * Math.PI * 2;
        const r = 0.8 + Math.random() * wanderR;
        this.patrolTarget.set(
          this.homePos.x + Math.cos(ang) * r,
          this.position.y,
          this.homePos.z + Math.sin(ang) * r
        );
        this.patrolWait = 2.4 + Math.random() * 3.0;
      }
    }
  }

  public updateAnimation(dt: number, horizontalSpeed: number, sprinting: boolean): void {
    this.idleTime += dt;
    this.root.position.copy(this.position);
    this.root.rotation.y = this.yaw;

    if (this.abilityTimer > 0) this.abilityTimer = Math.max(0, this.abilityTimer - dt);
    if (this.landSquash > 0) this.landSquash = Math.max(0, this.landSquash - dt * 4.5);

    // Eye glow & possession aura
    if (this.eyeGlowTimer > 0) this.eyeGlowTimer = Math.max(0, this.eyeGlowTimer - dt);
    const glowStrength = this.eyeGlowTimer > 0 ? 3.5 : this.isPossessed ? 1.15 : 0.15;
    for (const mat of this.eyeMaterials) {
      mat.emissive.setHex(0x5ef2df);
      mat.emissiveIntensity = glowStrength;
    }
    const targetAura = this.eyeGlowTimer > 0 ? 4.5 : this.isPossessed ? 0.9 : 0.0;
    this.auraLight.intensity += (targetAura - this.auraLight.intensity) * Math.min(1, dt * 8);

    const speedRatio = Math.min(1.4, horizontalSpeed / Math.max(1, this.config.moveSpeed));
    const moving = horizontalSpeed > 0.25;
    if (moving) {
      const freq = this.species === 'fox' ? 11.5 : this.species === 'human' ? 8.2 : 5.0;
      this.animPhase += dt * freq * (sprinting ? 1.32 : Math.max(0.55, speedRatio));
    }

    const squashY = 1.0 - Math.sin(this.landSquash * Math.PI) * 0.12;
    const squashXZ = 1.0 + Math.sin(this.landSquash * Math.PI) * 0.07;
    this.root.scale.set(squashXZ, squashY, squashXZ);

    if (this.species === 'fox') {
      this.animateFox(speedRatio, moving);
    } else if (this.species === 'human') {
      this.animateHuman(speedRatio, moving);
    } else if (this.species === 'stoneback') {
      this.animateStoneback(speedRatio, moving);
    }
  }

  private animateFox(speedRatio: number, moving: boolean): void {
    const j = this.joints;
    const s = Math.sin(this.animPhase);
    const c = Math.cos(this.animPhase);
    const amp = moving ? 0.58 * Math.min(1.25, speedRatio) : 0;

    // Quadrupedal bounding/trotting gait
    if (j.leg_fl) j.leg_fl.rotation.x = this.grounded ? s * amp : -0.65;
    if (j.leg_fr) j.leg_fr.rotation.x = this.grounded ? -s * amp : -0.55;
    if (j.leg_bl) j.leg_bl.rotation.x = this.grounded ? -s * amp : 0.65;
    if (j.leg_br) j.leg_br.rotation.x = this.grounded ? s * amp : 0.55;

    if (j.body) {
      j.body.rotation.x = moving ? c * 0.08 * speedRatio : Math.sin(this.idleTime * 2.2) * 0.02;
    }
    if (j.tail) {
      j.tail.rotation.y = Math.sin(this.idleTime * (moving ? 9 : 3.2)) * (moving ? 0.35 : 0.22);
      j.tail.rotation.x = moving ? -0.15 + Math.cos(this.animPhase) * 0.12 : 0.05;
    }
    if (j.head) {
      j.head.rotation.y = moving ? 0 : Math.sin(this.idleTime * 1.4) * 0.16;
      j.head.rotation.x = this.abilityTimer > 0 ? -0.25 : 0;
    }
    if (j.ear_l) j.ear_l.rotation.z = Math.sin(this.idleTime * 3.7) * 0.08;
    if (j.ear_r) j.ear_r.rotation.z = -Math.sin(this.idleTime * 3.7 + 0.7) * 0.08;
  }

  private animateHuman(speedRatio: number, moving: boolean): void {
    const j = this.joints;
    const s = Math.sin(this.animPhase);
    const amp = moving ? 0.55 * Math.min(1.25, speedRatio) : 0;

    if (j.leg_l) j.leg_l.rotation.x = this.grounded ? s * amp : -0.35;
    if (j.leg_r) j.leg_r.rotation.x = this.grounded ? -s * amp : 0.25;

    if (this.abilityTimer > 0) {
      // Reaching forward to channel ancient rune mechanism
      const reach = Math.sin((this.abilityTimer / 0.75) * Math.PI);
      if (j.arm_r) j.arm_r.rotation.x = -1.35 * reach;
      if (j.arm_l) j.arm_l.rotation.x = -0.65 * reach;
    } else {
      if (j.arm_l) j.arm_l.rotation.x = this.grounded ? -s * amp * 0.85 : -0.55;
      if (j.arm_r) j.arm_r.rotation.x = this.grounded ? s * amp * 0.85 : -0.45;
    }

    if (j.torso) {
      j.torso.rotation.x = moving ? 0.08 * speedRatio : Math.sin(this.idleTime * 2.0) * 0.015;
    }
    if (j.head) {
      j.head.rotation.y = moving ? 0 : Math.sin(this.idleTime * 1.1) * 0.12;
    }
  }

  private animateStoneback(speedRatio: number, moving: boolean): void {
    const j = this.joints;
    const s = Math.sin(this.animPhase);
    const amp = moving ? 0.42 * Math.min(1.2, speedRatio) : 0;

    if (this.abilityTimer > 0) {
      // Rear up then slam fists into the ground!
      const p = 1.0 - this.abilityTimer / 0.85;
      const slam = p < 0.45 ? -(p / 0.45) * 1.25 : -1.25 + ((p - 0.45) / 0.55) * 1.75;
      if (j.arm_l) j.arm_l.rotation.x = slam;
      if (j.arm_r) j.arm_r.rotation.x = slam;
      if (j.body) j.body.rotation.x = p < 0.45 ? -0.25 * (p / 0.45) : 0.22 * ((p - 0.45) / 0.55);
    } else {
      if (j.arm_l) j.arm_l.rotation.x = s * amp;
      if (j.arm_r) j.arm_r.rotation.x = -s * amp;
      if (j.leg_l) j.leg_l.rotation.x = -s * amp * 0.85;
      if (j.leg_r) j.leg_r.rotation.x = s * amp * 0.85;
      if (j.body) {
        j.body.rotation.z = moving ? s * 0.06 : 0;
        j.body.rotation.x = Math.sin(this.idleTime * 1.5) * 0.025;
      }
    }
    if (j.head) {
      j.head.rotation.y = moving ? 0 : Math.sin(this.idleTime * 0.9) * 0.10;
    }
  }
}
