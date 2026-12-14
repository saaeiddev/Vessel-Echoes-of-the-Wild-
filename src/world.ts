import * as THREE from 'three';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';

export interface BoxCollider {
  id: string;
  minX: number;
  maxX: number;
  minY: number;
  maxY: number;
  minZ: number;
  maxZ: number;
  active: boolean;
  /** If true, entities shorter than ceilingHeight (like the Fox) can pass under! */
  ceilingHeight?: number;
  /** If true, blocks Echo spiritual form as well as tall bodies */
  blocksEcho?: boolean;
}

export interface CylinderCollider {
  x: number;
  z: number;
  radius: number;
}

interface DebrisChunk {
  mesh: THREE.Mesh;
  vel: THREE.Vector3;
  rotVel: THREE.Vector3;
  settled: boolean;
}

export class ForgottenValleyWorld {
  public readonly group = new THREE.Group();
  public readonly cameraRayMeshes: THREE.Object3D[] = [];
  public readonly boxColliders: BoxCollider[] = [];
  public readonly cylColliders: CylinderCollider[] = [];

  // Key interactive world landmarks
  public readonly foxTunnelEntrance = new THREE.Vector3(14, 0, 10);
  public readonly foxTunnelExit = new THREE.Vector3(14, 0, -2);
  public readonly runePedestalPos = new THREE.Vector3(9.2, 0, -14.2);
  public readonly sealedGatePos = new THREE.Vector3(0, 0, -22);
  public readonly crackedWallPos = new THREE.Vector3(-14, 0, -48);
  public readonly sanctuaryPos = new THREE.Vector3(-16, 0, -66);

  // Interactive visual references
  private gateMesh!: THREE.Mesh;
  private gateOpenProgress = 0;
  public gateOpen = false;
  private gateCollider!: BoxCollider;

  private runeCrystal!: THREE.Mesh;
  private runeLight!: THREE.PointLight;

  private crackedWallGroup = new THREE.Group();
  private crackedWallCollider!: BoxCollider;
  public wallShattered = false;
  private debrisChunks: DebrisChunk[] = [];

  // Optional tactile Stoneback boulder & pressure plate
  public boulderMesh!: THREE.Mesh;
  public boulderPos = new THREE.Vector3(-6.5, 0, -44);
  public pressurePlatePos = new THREE.Vector3(-10.0, 0, -44);
  public plateActivated = false;
  private plateMesh!: THREE.Mesh;

  // Scent vision hidden trail (illuminates when Fox activates F)
  private scentGroup = new THREE.Group();
  private scentNodes: THREE.Mesh[] = [];
  public scentIntensity = 0;

  // Sanctuary awakening elements
  private sanctuaryCrystal: THREE.Object3D | null = null;
  private awakeningBeams: THREE.Mesh[] = [];
  private awakeningLight!: THREE.PointLight;
  public awakeningProgress = 0;

  // Animated water, waterfall, and floating forest motes
  private waterMesh!: THREE.Mesh;
  private waterfallParticles!: THREE.Points;
  private forestMotes!: THREE.Points;
  private shockwaveRing!: THREE.Mesh;
  private shockwaveTimer = 0;
  private time = 0;

  // Textures
  private grassTex: THREE.Texture;
  private stoneTex: THREE.Texture;

  constructor(scene: THREE.Scene) {
    const texLoader = new THREE.TextureLoader();
    this.grassTex = texLoader.load('assets/textures/grass_moss.png');
    this.grassTex.colorSpace = THREE.SRGBColorSpace;
    this.grassTex.wrapS = THREE.RepeatWrapping;
    this.grassTex.wrapT = THREE.RepeatWrapping;
    this.grassTex.repeat.set(24, 24);

    this.stoneTex = texLoader.load('assets/textures/ancient_stone.png');
    this.stoneTex.colorSpace = THREE.SRGBColorSpace;
    this.stoneTex.wrapS = THREE.RepeatWrapping;
    this.stoneTex.wrapT = THREE.RepeatWrapping;
    this.stoneTex.repeat.set(3, 2);

    this.buildTerrain();
    this.buildRiverAndWaterfall();
    this.buildStage1FoxTunnel();
    this.buildStage2RuinGate();
    this.buildStage3CrackedWallAndBoulder();
    this.buildScentTrail();
    this.buildAtmosphericMotes();
    this.buildShockwaveRing();

    scene.add(this.group);
  }

  /**
   * Continuous analytical heightfield for The Forgotten Valley.
   * Flat playable clearings & pathways, gentle rolling hills, carved riverbed, and outer valley rim.
   */
  public getTerrainHeight(x: number, z: number): number {
    // Gentle organic rolling hills
    let h =
      Math.sin(x * 0.045) * Math.cos(z * 0.045) * 1.15 +
      Math.sin(x * 0.11 + z * 0.07) * 0.35;

    // Flatten key gameplay clearings smoothly
    const flatten = (cx: number, cz: number, r: number, targetH: number) => {
      const d = Math.hypot(x - cx, z - cz);
      if (d < r) {
        const t = 1 - d / r;
        const smooth = t * t * (3 - 2 * t);
        h = h * (1 - smooth) + targetH * smooth;
      }
    };

    flatten(0, 42, 13, 0.2);       // Spawn clearing
    flatten(2.5, 25, 11, 0.25);    // Fox pathway
    flatten(14, 4, 10, 0.25);      // Fox tunnel corridor
    flatten(12, -16, 13, 0.3);     // Sunken Ruin Courtyard (Human)
    flatten(0, -22, 9, 0.35);      // Stone bridge & gate crossing
    flatten(-6, -39, 14, 0.35);    // Basalt Gorge (Stoneback)
    flatten(-14, -48, 8, 0.4);     // Cracked wall pass
    flatten(-16, -66, 14, 1.1);    // Elevated Sanctuary of Echoes

    // Carve turquoise river channel curving through z = -22 (under the bridge at x=0)
    const riverZ = -22 + Math.sin(x * 0.08) * 3.5;
    const distRiver = Math.abs(z - riverZ);
    const onBridge = Math.abs(x) < 4.2 && Math.abs(z + 22) < 6.5;
    if (distRiver < 5.5 && !onBridge) {
      const t = 1 - distRiver / 5.5;
      h -= t * t * 1.9;
    }

    // Natural valley mountain rim around playable bounds (radius ~76m)
    const radial = Math.hypot(x * 0.95, (z + 12) * 0.78);
    if (radial > 58) {
      const rim = (radial - 58) / 22;
      h += rim * rim * 11.5;
    }

    return h;
  }

  private buildTerrain(): void {
    const size = 180;
    const segs = 128;
    const geo = new THREE.PlaneGeometry(size, size, segs, segs);
    geo.rotateX(-Math.PI / 2);

    const pos = geo.attributes.position;
    const colors = new Float32Array(pos.count * 3);
    const col = new THREE.Color();

    for (let i = 0; i < pos.count; i++) {
      const x = pos.getX(i);
      const z = pos.getZ(i);
      const y = this.getTerrainHeight(x, z);
      pos.setY(i, y);

      // Subtle biome vertex tinting (emerald meadow, mossy stone path, sandy riverbank)
      if (y < -0.35) {
        col.setRGB(0.62, 0.72, 0.65); // wet riverbank
      } else if (y > 3.5) {
        col.setRGB(0.56, 0.62, 0.54); // rocky valley cliffs
      } else {
        const pathDist = Math.min(
          Math.abs(x - 1.5) * (z > 6 && z < 44 ? 1 : 9),
          Math.abs(x - 14) * (z > -18 && z < 16 ? 1 : 9),
          Math.abs(z + 22) * (x > -8 && x < 14 ? 1 : 9)
        );
        if (pathDist < 2.8) {
          col.setRGB(0.95, 0.90, 0.76); // warm sunlit dirt trail
        } else {
          col.setRGB(0.84, 0.96, 0.84); // lush emerald valley grass
        }
      }
      colors[i * 3] = col.r;
      colors[i * 3 + 1] = col.g;
      colors[i * 3 + 2] = col.b;
    }

    geo.setAttribute('color', new THREE.BufferAttribute(colors, 3));
    geo.computeVertexNormals();
    if (typeof geo.computeBoundsTree === 'function') {
      geo.computeBoundsTree();
    }

    const mat = new THREE.MeshStandardMaterial({
      map: this.grassTex,
      vertexColors: true,
      roughness: 0.92,
      metalness: 0.0,
    });
    const terrain = new THREE.Mesh(geo, mat);
    terrain.receiveShadow = true;
    this.group.add(terrain);
    this.cameraRayMeshes.push(terrain);
  }

  private buildRiverAndWaterfall(): void {
    // Reflective turquoise river water plane
    const waterGeo = new THREE.PlaneGeometry(140, 26, 32, 8);
    waterGeo.rotateX(-Math.PI / 2);
    const waterMat = new THREE.MeshStandardMaterial({
      color: 0x26b8b0,
      emissive: 0x0a3d3b,
      emissiveIntensity: 0.35,
      roughness: 0.14,
      metalness: 0.35,
      transparent: true,
      opacity: 0.84,
    });
    this.waterMesh = new THREE.Mesh(waterGeo, waterMat);
    this.waterMesh.position.set(0, -0.42, -22);
    this.waterMesh.receiveShadow = true;
    this.group.add(this.waterMesh);

    // Stone Bridge crossing the river at x=0, z=-22
    const bridgeMat = new THREE.MeshStandardMaterial({
      map: this.stoneTex,
      color: 0xd0cbb8,
      roughness: 0.85,
    });
    const bridgeDeck = new THREE.Mesh(new THREE.BoxGeometry(6.8, 0.7, 11.5), bridgeMat);
    bridgeDeck.position.set(0, 0.08, -22);
    bridgeDeck.receiveShadow = true;
    bridgeDeck.castShadow = true;
    this.group.add(bridgeDeck);
    this.cameraRayMeshes.push(bridgeDeck);

    // Low stone bridge parapets
    for (const sx of [-3.15, 3.15]) {
      const parapet = new THREE.Mesh(new THREE.BoxGeometry(0.45, 0.85, 11.5), bridgeMat);
      parapet.position.set(sx, 0.75, -22);
      parapet.castShadow = true;
      parapet.receiveShadow = true;
      this.group.add(parapet);
    }

    // Scenic Waterfall cascading down the eastern cliff into the river at (-28, y, -22)
    const wfCliff = new THREE.Mesh(
      new THREE.CylinderGeometry(4.5, 6.2, 14, 9),
      new THREE.MeshStandardMaterial({ map: this.stoneTex, color: 0x7b8278, roughness: 0.92 })
    );
    wfCliff.position.set(-28, 5.5, -23);
    wfCliff.castShadow = true;
    wfCliff.receiveShadow = true;
    this.group.add(wfCliff);

    const wfSheet = new THREE.Mesh(
      new THREE.PlaneGeometry(4.2, 12.5),
      new THREE.MeshBasicMaterial({
        color: 0x7df5ee,
        transparent: true,
        opacity: 0.62,
        side: THREE.DoubleSide,
      })
    );
    wfSheet.position.set(-24.2, 5.2, -22);
    wfSheet.rotation.y = Math.PI * 0.48;
    this.group.add(wfSheet);

    // Waterfall mist particles
    const count = 48;
    const arr = new Float32Array(count * 3);
    for (let i = 0; i < count; i++) {
      arr[i * 3] = -24 + (Math.random() - 0.5) * 4.5;
      arr[i * 3 + 1] = Math.random() * 11;
      arr[i * 3 + 2] = -22 + (Math.random() - 0.5) * 4.5;
    }
    const mistGeo = new THREE.BufferGeometry();
    mistGeo.setAttribute('position', new THREE.BufferAttribute(arr, 3));
    const mistMat = new THREE.PointsMaterial({
      color: 0xdffef9,
      size: 0.85,
      transparent: true,
      opacity: 0.55,
      depthWrite: false,
    });
    this.waterfallParticles = new THREE.Points(mistGeo, mistMat);
    this.group.add(this.waterfallParticles);
  }

  /**
   * Stage 1: Natural Rock Ridge dividing Southern Forest from Sunken Ruin Courtyard,
   * pierced ONLY by a low mossy Fox Burrow Tunnel at x=14, z=4 (height 1.15m).
   */
  private buildStage1FoxTunnel(): void {
    const rockMat = new THREE.MeshStandardMaterial({
      map: this.stoneTex,
      color: 0x7e8577,
      roughness: 0.9,
    });
    const vineMat = new THREE.MeshStandardMaterial({
      color: 0x265c32,
      roughness: 0.85,
    });

    // Left cliff ridge (x from -46 to 11.4 at z=4)
    const leftWall = new THREE.Mesh(new THREE.BoxGeometry(57, 6.2, 4.6), rockMat);
    leftWall.position.set(-17.3, 3.0, 4);
    leftWall.castShadow = true;
    leftWall.receiveShadow = true;
    this.group.add(leftWall);
    this.cameraRayMeshes.push(leftWall);
    this.boxColliders.push({
      id: 'ridge_left',
      minX: -46,
      maxX: 11.4,
      minY: -2,
      maxY: 8,
      minZ: 1.5,
      maxZ: 6.5,
      active: true,
      blocksEcho: true,
    });

    // Right cliff ridge (x from 16.6 to 48 at z=4)
    const rightWall = new THREE.Mesh(new THREE.BoxGeometry(31.4, 6.2, 4.6), rockMat);
    rightWall.position.set(32.3, 3.0, 4);
    rightWall.castShadow = true;
    rightWall.receiveShadow = true;
    this.group.add(rightWall);
    this.cameraRayMeshes.push(rightWall);
    this.boxColliders.push({
      id: 'ridge_right',
      minX: 16.6,
      maxX: 48,
      minY: -2,
      maxY: 8,
      minZ: 1.5,
      maxZ: 6.5,
      active: true,
      blocksEcho: true,
    });

    // Low Rock Arch / Undergrowth Roof over the Fox Tunnel (x: 11.4..16.6, z: 1.5..6.5, clear height = 1.25m!)
    const tunnelRoof = new THREE.Mesh(new THREE.BoxGeometry(6.0, 4.5, 5.2), rockMat);
    tunnelRoof.position.set(14.0, 3.65, 4.0); // Bottom is at y = 1.40m (above terrain 0.25 -> ~1.15m clearance)
    tunnelRoof.castShadow = true;
    tunnelRoof.receiveShadow = true;
    this.group.add(tunnelRoof);
    this.cameraRayMeshes.push(tunnelRoof);

    // Decorative mossy bramble vines framing the low tunnel opening
    const vineTrim = new THREE.Mesh(new THREE.BoxGeometry(5.6, 0.45, 5.4), vineMat);
    vineTrim.position.set(14.0, 1.45, 4.0);
    this.group.add(vineTrim);

    // Low-ceiling collider: Fox (height 0.85) slips right through; Human (1.8), Stoneback (2.45), and Echo (1.45) cannot!
    this.boxColliders.push({
      id: 'fox_tunnel_low_ceiling',
      minX: 11.4,
      maxX: 16.6,
      minY: -2,
      maxY: 8,
      minZ: 1.5,
      maxZ: 6.5,
      active: true,
      ceilingHeight: 1.15,
      blocksEcho: true,
    });

    // Also add flanking ridge boulders so it looks natural and sculpted
    const boulderCoords = [
      [-8, 4.5, 3.2], [2, 3.8, 3.6], [8.8, 4.2, 2.8], [19.2, 4.2, 2.9], [25, 4.8, 3.4],
    ];
    for (const [bx, bz, br] of boulderCoords) {
      const b = new THREE.Mesh(new THREE.DodecahedronGeometry(br, 1), rockMat);
      b.position.set(bx, this.getTerrainHeight(bx, bz) + br * 0.45, bz);
      b.scale.set(1.2, 0.9, 1.0);
      b.castShadow = true;
      b.receiveShadow = true;
      this.group.add(b);
    }
  }

  /**
   * Stage 2: Ancient Sealed Stone Gate blocking the river bridge at (0, y, -22)
   * and Ancient Rune Pedestal at (9.2, y, -18.5) that only Human Scout can activate.
   */
  private buildStage2RuinGate(): void {
    const stoneMat = new THREE.MeshStandardMaterial({
      map: this.stoneTex,
      color: 0xc2beae,
      roughness: 0.86,
    });

    // Riverbank ancient barrier walls flanking the bridge so player must open the gate
    const wallLeft = new THREE.Mesh(new THREE.BoxGeometry(36, 5.5, 2.4), stoneMat);
    wallLeft.position.set(-21.5, 2.6, -22);
    wallLeft.castShadow = true;
    wallLeft.receiveShadow = true;
    this.group.add(wallLeft);
    this.cameraRayMeshes.push(wallLeft);
    this.boxColliders.push({
      id: 'river_wall_left',
      minX: -40,
      maxX: -3.5,
      minY: -2,
      maxY: 8,
      minZ: -23.5,
      maxZ: -20.5,
      active: true,
      blocksEcho: true,
    });

    const wallRight = new THREE.Mesh(new THREE.BoxGeometry(36, 5.5, 2.4), stoneMat);
    wallRight.position.set(21.5, 2.6, -22);
    wallRight.castShadow = true;
    wallRight.receiveShadow = true;
    this.group.add(wallRight);
    this.cameraRayMeshes.push(wallRight);
    this.boxColliders.push({
      id: 'river_wall_right',
      minX: 3.5,
      maxX: 40,
      minY: -2,
      maxY: 8,
      minZ: -23.5,
      maxZ: -20.5,
      active: true,
      blocksEcho: true,
    });

    // The Sealed Stone Gate slab (slides upward when Human activates the rune!)
    const gateMat = new THREE.MeshStandardMaterial({
      map: this.stoneTex,
      color: 0x9aa39b,
      emissive: 0x164a46,
      emissiveIntensity: 0.35,
      roughness: 0.82,
    });
    this.gateMesh = new THREE.Mesh(new THREE.BoxGeometry(7.2, 4.8, 1.2), gateMat);
    this.gateMesh.position.set(0, 2.5, -22);
    this.gateMesh.castShadow = true;
    this.gateMesh.receiveShadow = true;
    this.group.add(this.gateMesh);
    this.cameraRayMeshes.push(this.gateMesh);

    this.gateCollider = {
      id: 'sealed_stone_gate',
      minX: -3.6,
      maxX: 3.6,
      minY: -2,
      maxY: 8,
      minZ: -23.1,
      maxZ: -20.9,
      active: true,
      blocksEcho: true,
    };
    this.boxColliders.push(this.gateCollider);

    // Ancient Rune Pedestal Mechanism at (9.2, y, -18.5)
    const py = this.getTerrainHeight(this.runePedestalPos.x, this.runePedestalPos.z);
    this.runePedestalPos.y = py;

    const pedBase = new THREE.Mesh(new THREE.CylinderGeometry(0.65, 0.88, 1.35, 8), stoneMat);
    pedBase.position.set(this.runePedestalPos.x, py + 0.67, this.runePedestalPos.z);
    pedBase.castShadow = true;
    pedBase.receiveShadow = true;
    this.group.add(pedBase);

    const crystalMat = new THREE.MeshStandardMaterial({
      color: 0x62f7e4,
      emissive: 0x35e0cc,
      emissiveIntensity: 1.4,
      roughness: 0.2,
    });
    this.runeCrystal = new THREE.Mesh(new THREE.OctahedronGeometry(0.36, 0), crystalMat);
    this.runeCrystal.position.set(this.runePedestalPos.x, py + 1.85, this.runePedestalPos.z);
    this.group.add(this.runeCrystal);

    this.runeLight = new THREE.PointLight(0x5ef2df, 2.8, 9, 1.6);
    this.runeLight.position.copy(this.runeCrystal.position);
    this.group.add(this.runeLight);

    this.cylColliders.push({ x: this.runePedestalPos.x, z: this.runePedestalPos.z, radius: 0.85 });
  }

  /**
   * Stage 3: Basalt Gorge wall with a massive Cracked Stone Obstruction at (-14, y, -48)
   * that ONLY the Stoneback's Heavy Smash can shatter, plus a pushable boulder & pressure plate.
   */
  private buildStage3CrackedWallAndBoulder(): void {
    const cliffMat = new THREE.MeshStandardMaterial({
      map: this.stoneTex,
      color: 0x6f736e,
      roughness: 0.92,
    });

    // Flanking basalt cliffs at z = -48
    const leftCliff = new THREE.Mesh(new THREE.BoxGeometry(34, 7.2, 4.2), cliffMat);
    leftCliff.position.set(-34.8, 3.5, -48);
    leftCliff.castShadow = true;
    leftCliff.receiveShadow = true;
    this.group.add(leftCliff);
    this.cameraRayMeshes.push(leftCliff);
    this.boxColliders.push({
      id: 'gorge_left',
      minX: -52,
      maxX: -17.8,
      minY: -2,
      maxY: 9,
      minZ: -50.2,
      maxZ: -45.8,
      active: true,
      blocksEcho: true,
    });

    const rightCliff = new THREE.Mesh(new THREE.BoxGeometry(56, 7.2, 4.2), cliffMat);
    rightCliff.position.set(17.8, 3.5, -48);
    rightCliff.castShadow = true;
    rightCliff.receiveShadow = true;
    this.group.add(rightCliff);
    this.cameraRayMeshes.push(rightCliff);
    this.boxColliders.push({
      id: 'gorge_right',
      minX: -10.2,
      maxX: 46,
      minY: -2,
      maxY: 9,
      minZ: -50.2,
      maxZ: -45.8,
      active: true,
      blocksEcho: true,
    });

    // Cracked Stone Wall (x: -17.8..-10.2, z: -48)
    const wallY = this.getTerrainHeight(-14, -48);
    this.crackedWallPos.y = wallY;
    const crackedMat = new THREE.MeshStandardMaterial({
      map: this.stoneTex,
      color: 0x9b9282,
      emissive: 0xd98732,
      emissiveIntensity: 0.25,
      roughness: 0.88,
    });
    const fissureMat = new THREE.MeshBasicMaterial({ color: 0xffb84d });

    // Build wall from stacked cracked blocks so it reads unmistakably as destructible
    const mainSlab = new THREE.Mesh(new THREE.BoxGeometry(7.6, 5.2, 2.2), crackedMat);
    mainSlab.position.set(-14, wallY + 2.6, -48);
    mainSlab.castShadow = true;
    mainSlab.receiveShadow = true;
    this.crackedWallGroup.add(mainSlab);

    // Glowing amber fracture veins across the wall face
    for (let i = 0; i < 5; i++) {
      const crack = new THREE.Mesh(new THREE.BoxGeometry(0.16, 2.4 + (i % 2) * 0.9, 2.32), fissureMat);
      crack.position.set(-16.2 + i * 1.1, wallY + 2.3 + (i % 2) * 0.4, -48);
      crack.rotation.z = (i % 2 === 0 ? 1 : -1) * 0.28;
      this.crackedWallGroup.add(crack);
    }

    this.group.add(this.crackedWallGroup);
    this.cameraRayMeshes.push(mainSlab);

    this.crackedWallCollider = {
      id: 'cracked_stone_wall',
      minX: -17.9,
      maxX: -10.1,
      minY: -2,
      maxY: 9,
      minZ: -49.5,
      maxZ: -46.5,
      active: true,
      blocksEcho: true,
    };
    this.boxColliders.push(this.crackedWallCollider);

    // Pushable Mossy Boulder + Heavy Pressure Plate in the Basalt Gorge
    const by = this.getTerrainHeight(this.boulderPos.x, this.boulderPos.z);
    this.boulderPos.y = by + 1.05;
    this.boulderMesh = new THREE.Mesh(
      new THREE.DodecahedronGeometry(1.1, 1),
      new THREE.MeshStandardMaterial({ map: this.stoneTex, color: 0x869480, roughness: 0.9 })
    );
    this.boulderMesh.position.copy(this.boulderPos);
    this.boulderMesh.castShadow = true;
    this.boulderMesh.receiveShadow = true;
    this.group.add(this.boulderMesh);

    const py = this.getTerrainHeight(this.pressurePlatePos.x, this.pressurePlatePos.z);
    this.pressurePlatePos.y = py;
    this.plateMesh = new THREE.Mesh(
      new THREE.CylinderGeometry(1.5, 1.65, 0.24, 16),
      new THREE.MeshStandardMaterial({
        color: 0x5c6862,
        emissive: 0x1c4a46,
        emissiveIntensity: 0.4,
        roughness: 0.75,
      })
    );
    this.plateMesh.position.set(this.pressurePlatePos.x, py + 0.12, this.pressurePlatePos.z);
    this.plateMesh.receiveShadow = true;
    this.group.add(this.plateMesh);
  }

  /**
   * Hidden Scent Trail from the Fox's clearing through the Low Fox Tunnel into the Sunken Ruin Courtyard.
   */
  private buildScentTrail(): void {
    const waypoints: Array<[number, number]> = [
      [3, 24], [5.5, 20.5], [8.5, 17], [11.5, 13.5], [13.8, 10.2],
      [14, 7], [14, 4], [14, 1], [14, -2.5], [14, -7], [14, -12],
    ];
    const geo = new THREE.SphereGeometry(0.28, 10, 8);
    for (let i = 0; i < waypoints.length; i++) {
      const [wx, wz] = waypoints[i];
      const wy = this.getTerrainHeight(wx, wz) + 0.45;
      const mat = new THREE.MeshBasicMaterial({
        color: i % 2 === 0 ? 0xf5d46e : 0x5ef2df,
        transparent: true,
        opacity: 0.0,
        blending: THREE.AdditiveBlending,
        depthWrite: false,
      });
      const orb = new THREE.Mesh(geo, mat);
      orb.position.set(wx, wy, wz);
      this.scentGroup.add(orb);
      this.scentNodes.push(orb);
    }
    this.group.add(this.scentGroup);
  }

  private buildAtmosphericMotes(): void {
    const count = 160;
    const arr = new Float32Array(count * 3);
    for (let i = 0; i < count; i++) {
      arr[i * 3] = (Math.random() - 0.5) * 110;
      arr[i * 3 + 1] = 0.8 + Math.random() * 9.0;
      arr[i * 3 + 2] = -70 + Math.random() * 120;
    }
    const geo = new THREE.BufferGeometry();
    geo.setAttribute('position', new THREE.BufferAttribute(arr, 3));
    const mat = new THREE.PointsMaterial({
      color: 0xf7ebae,
      size: 0.24,
      transparent: true,
      opacity: 0.55,
      blending: THREE.AdditiveBlending,
      depthWrite: false,
    });
    this.forestMotes = new THREE.Points(geo, mat);
    this.group.add(this.forestMotes);
  }

  private buildShockwaveRing(): void {
    const geo = new THREE.RingGeometry(0.5, 1.25, 32);
    geo.rotateX(-Math.PI / 2);
    const mat = new THREE.MeshBasicMaterial({
      color: 0xffd17a,
      transparent: true,
      opacity: 0,
      side: THREE.DoubleSide,
      blending: THREE.AdditiveBlending,
      depthWrite: false,
    });
    this.shockwaveRing = new THREE.Mesh(geo, mat);
    this.shockwaveRing.visible = false;
    this.group.add(this.shockwaveRing);
  }

  /**
   * Loads Blender .glb environment models (instanced forest trees, ancient arches, awakening sanctuary).
   */
  public async loadEnvironmentModels(loader: GLTFLoader): Promise<void> {
    const [treeGltf, archGltf, sanctuaryGltf] = await Promise.all([
      loader.loadAsync('assets/models/ancient_tree.glb'),
      loader.loadAsync('assets/models/ruin_arch.glb'),
      loader.loadAsync('assets/models/sanctuary.glb'),
    ]);

    // 1. Place ancient forest trees framing the valley (keeping spawn sightlines & paths open!)
    const treeTemplate = treeGltf.scene;
    const treePositions: Array<[number, number, number]> = [
      // Spawn clearing border (unobstructed North view!)
      [-9, 44, 1.1], [10, 43, 1.2], [-13, 36, 1.05], [13, 35, 1.15],
      [-8, 28, 1.25], [11, 26, 0.95], [-15, 22, 1.3], [18, 21, 1.1],
      [-10, 14, 1.15], [3, 13, 0.95], [22, 14, 1.2], [-18, 12, 1.3],
      // Sunken Ruin Courtyard border
      [24, -4, 1.15], [25, -14, 1.25], [20, -20, 1.0], [5, -6, 0.9],
      [-9, -8, 1.2], [-17, -12, 1.3],
      // Basalt Gorge & Riverbank
      [14, -30, 1.2], [9, -37, 1.1], [4, -44, 1.25], [-18, -32, 1.15],
      [-23, -41, 1.3], [-28, -33, 1.1],
      // Sanctuary grove
      [-28, -62, 1.2], [-27, -73, 1.3], [-4, -61, 1.15], [-5, -72, 1.2],
      [-16, -79, 1.35],
      // Outer lush forest canopy ring
      [-26, 34, 1.4], [26, 32, 1.35], [-28, 16, 1.4], [29, 8, 1.3],
      [30, -28, 1.4], [-32, -52, 1.35], [12, -56, 1.3], [0, -76, 1.35],
    ];

    for (let i = 0; i < treePositions.length; i++) {
      const [tx, tz, scale] = treePositions[i];
      const clone = treeTemplate.clone(true);
      const ty = this.getTerrainHeight(tx, tz);
      clone.position.set(tx, ty - 0.15, tz);
      clone.scale.setScalar(scale);
      clone.rotation.y = (i * 2.39996) % (Math.PI * 2);
      clone.traverse((c) => {
        if ((c as THREE.Mesh).isMesh) {
          c.castShadow = true;
          c.receiveShadow = true;
        }
      });
      this.group.add(clone);
      this.cylColliders.push({ x: tx, z: tz, radius: 0.65 * scale });
    }

    // 2. Place Ruin Archways as heroic sightline landmarks
    const archSpots: Array<[number, number, number]> = [
      [1.2, 31, 0.08],      // Framing the opening sightline toward the Fox!
      [14, -10.5, 0.0],     // Framing the Sunken Ruin Courtyard
      [0, -22, 0.0],        // Framing the Sealed Bridge Gate
    ];
    for (const [ax, az, rot] of archSpots) {
      const arch = archGltf.scene.clone(true);
      arch.position.set(ax, this.getTerrainHeight(ax, az) - 0.1, az);
      arch.rotation.y = rot;
      arch.traverse((c) => {
        if ((c as THREE.Mesh).isMesh) {
          c.castShadow = true;
          c.receiveShadow = true;
        }
      });
      this.group.add(arch);
    }

    // 3. Place the Awakening Sanctuary at (-16, y, -66)
    const sy = this.getTerrainHeight(this.sanctuaryPos.x, this.sanctuaryPos.z);
    this.sanctuaryPos.y = sy;
    const sanc = sanctuaryGltf.scene;
    sanc.position.set(this.sanctuaryPos.x, sy - 0.05, this.sanctuaryPos.z);
    sanc.traverse((c) => {
      if ((c as THREE.Mesh).isMesh) {
        c.castShadow = true;
        c.receiveShadow = true;
      }
      if (c.name === 'sanctuary_crystal') {
        this.sanctuaryCrystal = c;
      }
    });
    this.group.add(sanc);

    this.awakeningLight = new THREE.PointLight(0x5ef2df, 4.0, 20, 1.5);
    this.awakeningLight.position.set(this.sanctuaryPos.x, sy + 3.5, this.sanctuaryPos.z);
    this.group.add(this.awakeningLight);

    // Supernatural awakening light beams (hidden until Stage 4 climax)
    const beamGeo = new THREE.CylinderGeometry(0.28, 0.55, 28, 12, 1, true);
    const beamMat = new THREE.MeshBasicMaterial({
      color: 0x7efcf0,
      transparent: true,
      opacity: 0.0,
      blending: THREE.AdditiveBlending,
      side: THREE.DoubleSide,
      depthWrite: false,
    });
    const centralBeam = new THREE.Mesh(beamGeo, beamMat);
    centralBeam.position.set(this.sanctuaryPos.x, sy + 14, this.sanctuaryPos.z);
    this.group.add(centralBeam);
    this.awakeningBeams.push(centralBeam);
  }

  public openGate(): void {
    if (this.gateOpen) return;
    this.gateOpen = true;
    this.gateCollider.active = false;
    (this.runeCrystal.material as THREE.MeshStandardMaterial).emissive.setHex(0xffd269);
    this.runeLight.color.setHex(0xffd269);
    this.runeLight.intensity = 5.5;
  }

  public shatterCrackedWall(): void {
    if (this.wallShattered) return;
    this.wallShattered = true;
    this.crackedWallCollider.active = false;
    this.crackedWallGroup.visible = false;

    // Spawn 20 tumbling 3D stone debris chunks!
    const chunkMat = new THREE.MeshStandardMaterial({
      map: this.stoneTex,
      color: 0x9b9282,
      roughness: 0.9,
    });
    const baseY = this.crackedWallPos.y;
    for (let i = 0; i < 20; i++) {
      const size = 0.45 + Math.random() * 0.65;
      const mesh = new THREE.Mesh(new THREE.DodecahedronGeometry(size, 0), chunkMat);
      mesh.position.set(
        this.crackedWallPos.x + (Math.random() - 0.5) * 6.5,
        baseY + 0.6 + Math.random() * 3.8,
        this.crackedWallPos.z + (Math.random() - 0.5) * 1.4
      );
      mesh.castShadow = true;
      mesh.receiveShadow = true;
      this.group.add(mesh);
      this.debrisChunks.push({
        mesh,
        vel: new THREE.Vector3(
          (Math.random() - 0.5) * 9.5,
          3.5 + Math.random() * 6.5,
          -4.5 - Math.random() * 8.0
        ),
        rotVel: new THREE.Vector3(
          (Math.random() - 0.5) * 7,
          (Math.random() - 0.5) * 7,
          (Math.random() - 0.5) * 7
        ),
        settled: false,
      });
    }
  }

  public triggerShockwave(pos: THREE.Vector3): void {
    this.shockwaveRing.position.set(pos.x, this.getTerrainHeight(pos.x, pos.z) + 0.18, pos.z);
    this.shockwaveRing.scale.setScalar(0.5);
    this.shockwaveRing.visible = true;
    this.shockwaveTimer = 0.75;
  }

  public resetWorldState(gateOpen: boolean, wallShattered: boolean): void {
    this.gateOpen = gateOpen;
    this.gateOpenProgress = gateOpen ? 1 : 0;
    this.gateCollider.active = !gateOpen;
    this.gateMesh.position.y = gateOpen ? 7.3 : 2.5;
    (this.runeCrystal.material as THREE.MeshStandardMaterial).emissive.setHex(gateOpen ? 0xffd269 : 0x35e0cc);
    this.runeLight.color.setHex(gateOpen ? 0xffd269 : 0x5ef2df);

    // Clear old debris
    for (const d of this.debrisChunks) {
      this.group.remove(d.mesh);
      d.mesh.geometry.dispose();
    }
    this.debrisChunks = [];

    this.wallShattered = wallShattered;
    this.crackedWallCollider.active = !wallShattered;
    this.crackedWallGroup.visible = !wallShattered;

    this.boulderPos.set(-6.5, this.getTerrainHeight(-6.5, -44) + 1.05, -44);
    this.boulderMesh.position.copy(this.boulderPos);
    this.plateActivated = false;
    this.awakeningProgress = 0;
    for (const b of this.awakeningBeams) {
      (b.material as THREE.MeshBasicMaterial).opacity = 0;
    }
  }

  /**
   * Resolves horizontal collisions against active box colliders, trees, valley bounds, and pushable boulder.
   */
  public resolveCollision(
    pos: THREE.Vector3,
    radius: number,
    height: number,
    _canFloat: boolean,
    isEcho: boolean,
    isStoneback = false
  ): void {
    // 1. Keep inside playable valley rim
    const cx = pos.x;
    const cz = pos.z + 12;
    const maxR = 64;
    const d = Math.hypot(cx, cz * 0.82);
    if (d > maxR) {
      const s = maxR / d;
      pos.x = cx * s;
      pos.z = cz * s - 12;
    }

    // 2. Box colliders (ridges, tunnel ceiling, sealed gate, cracked wall)
    for (const box of this.boxColliders) {
      if (!box.active) continue;
      // Low-ceiling tunnel check: short bodies (Fox) pass right under!
      if (box.ceilingHeight !== undefined) {
        if (!isEcho && height <= box.ceilingHeight) {
          continue;
        }
      }

      const closestX = Math.max(box.minX, Math.min(pos.x, box.maxX));
      const closestZ = Math.max(box.minZ, Math.min(pos.z, box.maxZ));
      const dx = pos.x - closestX;
      const dz = pos.z - closestZ;
      const distSq = dx * dx + dz * dz;
      if (distSq < radius * radius) {
        if (distSq > 1e-6) {
          const dist = Math.sqrt(distSq);
          const push = radius - dist;
          pos.x += (dx / dist) * push;
          pos.z += (dz / dist) * push;
        } else {
          // Inside box: push out along nearest axis
          const dl = Math.abs(pos.x - box.minX);
          const dr = Math.abs(box.maxX - pos.x);
          const db = Math.abs(pos.z - box.minZ);
          const df = Math.abs(box.maxZ - pos.z);
          const m = Math.min(dl, dr, db, df);
          if (m === dl) pos.x = box.minX - radius;
          else if (m === dr) pos.x = box.maxX + radius;
          else if (m === db) pos.z = box.minZ - radius;
          else pos.z = box.maxZ + radius;
        }
      }
    }

    // 3. Tree trunks & pedestals
    for (const cyl of this.cylColliders) {
      const dx = pos.x - cyl.x;
      const dz = pos.z - cyl.z;
      const minD = radius + cyl.radius;
      const distSq = dx * dx + dz * dz;
      if (distSq < minD * minD && distSq > 1e-6) {
        const dist = Math.sqrt(distSq);
        const push = minD - dist;
        pos.x += (dx / dist) * push;
        pos.z += (dz / dist) * push;
      }
    }

    // 4. Pushable boulder in Basalt Gorge (Stoneback can shove it onto the pressure plate!)
    const bdx = pos.x - this.boulderPos.x;
    const bdz = pos.z - this.boulderPos.z;
    const bMin = radius + 1.1;
    const bDistSq = bdx * bdx + bdz * bdz;
    if (bDistSq < bMin * bMin && bDistSq > 1e-6) {
      const dist = Math.sqrt(bDistSq);
      const overlap = bMin - dist;
      const nx = bdx / dist;
      const nz = bdz / dist;
      if (isStoneback) {
        this.boulderPos.x -= nx * overlap * 0.65;
        this.boulderPos.z -= nz * overlap * 0.65;
        this.boulderPos.y = this.getTerrainHeight(this.boulderPos.x, this.boulderPos.z) + 1.05;
        this.boulderMesh.position.copy(this.boulderPos);
        this.boulderMesh.rotation.z += nx * overlap * 0.5;
        this.boulderMesh.rotation.x -= nz * overlap * 0.5;
        pos.x += nx * overlap * 0.35;
        pos.z += nz * overlap * 0.35;
      } else {
        pos.x += nx * overlap;
        pos.z += nz * overlap;
      }
    }
  }

  public update(dt: number, scentActive: boolean): void {
    this.time += dt;

    // Animate sealed gate sliding open
    if (this.gateOpen && this.gateOpenProgress < 1) {
      this.gateOpenProgress = Math.min(1, this.gateOpenProgress + dt * 0.55);
      const ease = 1 - Math.pow(1 - this.gateOpenProgress, 3);
      this.gateMesh.position.y = 2.5 + ease * 4.8;
    }

    // Spin & float rune crystal
    if (this.runeCrystal) {
      this.runeCrystal.rotation.y += dt * 1.6;
      this.runeCrystal.position.y = this.runePedestalPos.y + 1.85 + Math.sin(this.time * 2.8) * 0.12;
    }

    // Spin & float sanctuary crystal
    if (this.sanctuaryCrystal) {
      this.sanctuaryCrystal.rotation.y += dt * (1.2 + this.awakeningProgress * 4.0);
      this.sanctuaryCrystal.position.y = 3.2 + Math.sin(this.time * 2.2) * 0.18 + this.awakeningProgress * 1.4;
    }

    // Awakening beams & light swell
    if (this.awakeningProgress > 0) {
      for (const b of this.awakeningBeams) {
        (b.material as THREE.MeshBasicMaterial).opacity = Math.min(0.62, this.awakeningProgress * 0.75);
        b.scale.set(1 + this.awakeningProgress * 1.8, 1, 1 + this.awakeningProgress * 1.8);
      }
      this.awakeningLight.intensity = 4.0 + this.awakeningProgress * 14.0;
    }

    // Check heavy pressure plate activation (either Stoneback or Boulder on it)
    const boulderOnPlate = Math.hypot(
      this.boulderPos.x - this.pressurePlatePos.x,
      this.boulderPos.z - this.pressurePlatePos.z
    ) < 1.8;
    if (boulderOnPlate && !this.plateActivated) {
      this.plateActivated = true;
      (this.plateMesh.material as THREE.MeshStandardMaterial).emissive.setHex(0x5ef2df);
      (this.plateMesh.material as THREE.MeshStandardMaterial).emissiveIntensity = 1.6;
    }

    // Update tumbling cracked-wall stone debris
    for (const d of this.debrisChunks) {
      if (d.settled) continue;
      d.vel.y -= 20 * dt;
      d.mesh.position.addScaledVector(d.vel, dt);
      d.mesh.rotation.x += d.rotVel.x * dt;
      d.mesh.rotation.y += d.rotVel.y * dt;
      d.mesh.rotation.z += d.rotVel.z * dt;
      const ground = this.getTerrainHeight(d.mesh.position.x, d.mesh.position.z) + 0.35;
      if (d.mesh.position.y <= ground) {
        d.mesh.position.y = ground;
        d.vel.y *= -0.32;
        d.vel.x *= 0.65;
        d.vel.z *= 0.65;
        d.rotVel.multiplyScalar(0.6);
        if (Math.abs(d.vel.y) < 0.5 && d.vel.lengthSq() < 0.35) {
          d.settled = true;
        }
      }
    }

    // Update Scent Vision trail glow
    const targetScent = scentActive ? 1.0 : 0.0;
    this.scentIntensity += (targetScent - this.scentIntensity) * Math.min(1, dt * 6);
    for (let i = 0; i < this.scentNodes.length; i++) {
      const node = this.scentNodes[i];
      const mat = node.material as THREE.MeshBasicMaterial;
      if (this.scentIntensity > 0.02) {
        node.visible = true;
        const wave = 0.65 + 0.35 * Math.sin(this.time * 5.0 - i * 0.6);
        mat.opacity = this.scentIntensity * 0.85 * wave;
        node.scale.setScalar(0.85 + 0.35 * wave);
      } else {
        node.visible = false;
      }
    }

    // Shockwave ring animation
    if (this.shockwaveTimer > 0) {
      this.shockwaveTimer = Math.max(0, this.shockwaveTimer - dt);
      const p = 1.0 - this.shockwaveTimer / 0.75;
      this.shockwaveRing.scale.setScalar(0.8 + p * 8.5);
      (this.shockwaveRing.material as THREE.MeshBasicMaterial).opacity = (1 - p) * 0.85;
      if (this.shockwaveTimer <= 0) this.shockwaveRing.visible = false;
    }

    // Animate waterfall mist falling
    const wPos = this.waterfallParticles.geometry.attributes.position as THREE.BufferAttribute;
    for (let i = 0; i < wPos.count; i++) {
      let y = wPos.getY(i) - dt * 6.5;
      if (y < -0.2) y = 10.8;
      wPos.setY(i, y);
    }
    wPos.needsUpdate = true;

    // Gentle floating forest pollen motes
    this.forestMotes.position.y = Math.sin(this.time * 0.6) * 0.45;

    // Subtle river shimmer
    this.waterMesh.position.y = -0.42 + Math.sin(this.time * 1.4) * 0.04;
  }
}
