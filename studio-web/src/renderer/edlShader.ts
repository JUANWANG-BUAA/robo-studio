import * as THREE from 'three'

const EDL_VERTEX_SHADER = /* glsl */ `
varying vec2 vUv;

void main() {
  vUv = uv;
  gl_Position = vec4(position.xy, 0.0, 1.0);
}
`

const EDL_FRAGMENT_SHADER = /* glsl */ `
precision highp float;

uniform sampler2D tDiffuse;
uniform sampler2D tDepth;
uniform vec2 uResolution;
uniform float uCameraNear;
uniform float uCameraFar;
uniform float uEdlStrength;
uniform float uEdlRadius;

varying vec2 vUv;

float linearizeDepth(float depth, float nearZ, float farZ) {
  float zNdc = depth * 2.0 - 1.0;
  return (2.0 * nearZ * farZ) / max(0.0001, (farZ + nearZ - zNdc * (farZ - nearZ)));
}

void main() {
  vec4 baseColor = texture2D(tDiffuse, vUv);
  float centerDepth = texture2D(tDepth, vUv).x;

  // Preserve background pixels cleanly where depth buffer was cleared to 1.0
  if (centerDepth >= 0.99999) {
    gl_FragColor = baseColor;
    return;
  }

  float linearCenter = linearizeDepth(centerDepth, uCameraNear, uCameraFar);
  float logCenter = log2(max(0.001, linearCenter));

  vec2 texelStep = uEdlRadius / max(uResolution, vec2(1.0));
  float response = 0.0;

  // 8 circular neighborhood offsets (0, 45, 90, ..., 315 degrees)
  const float DIAG = 0.70710678;
  vec2 offsets[8];
  offsets[0] = vec2( 1.0,  0.0);
  offsets[1] = vec2( DIAG,  DIAG);
  offsets[2] = vec2( 0.0,  1.0);
  offsets[3] = vec2(-DIAG,  DIAG);
  offsets[4] = vec2(-1.0,  0.0);
  offsets[5] = vec2(-DIAG, -DIAG);
  offsets[6] = vec2( 0.0, -1.0);
  offsets[7] = vec2( DIAG, -DIAG);

  for (int i = 0; i < 8; i++) {
    vec2 sampleUv = clamp(vUv + offsets[i] * texelStep, vec2(0.0005), vec2(0.9995));
    float neighborDepth = texture2D(tDepth, sampleUv).x;
    if (neighborDepth < 0.99999) {
      float linearNeighbor = linearizeDepth(neighborDepth, uCameraNear, uCameraFar);
      float logNeighbor = log2(max(0.001, linearNeighbor));
      response += max(0.0, logCenter - logNeighbor);
    }
  }

  response /= 8.0;
  float shade = exp(-response * 300.0 * uEdlStrength);
  shade = clamp(shade, 0.14, 1.0);

  gl_FragColor = vec4(baseColor.rgb * shade, baseColor.a);
}
`

export interface EdlPassOptions {
  strength?: number
  radius?: number
}

/**
 * Two-Pass Screen-Space Eye-Dome Lighting (EDL) post-process pass.
 * When disabled, bypasses the offscreen render target completely for zero cost.
 */
export class EdlPass {
  private readonly target: THREE.WebGLRenderTarget
  private readonly depthTexture: THREE.DepthTexture
  private readonly postScene: THREE.Scene
  private readonly postCamera: THREE.OrthographicCamera
  private readonly postGeometry: THREE.PlaneGeometry
  private readonly postMaterial: THREE.ShaderMaterial
  private readonly postMesh: THREE.Mesh

  private width: number
  private height: number

  constructor(width: number, height: number, options: EdlPassOptions = {}) {
    this.width = Math.max(1, Math.floor(width))
    this.height = Math.max(1, Math.floor(height))

    this.depthTexture = new THREE.DepthTexture(this.width, this.height, THREE.UnsignedIntType)
    this.depthTexture.format = THREE.DepthFormat
    this.depthTexture.minFilter = THREE.NearestFilter
    this.depthTexture.magFilter = THREE.NearestFilter
    this.depthTexture.generateMipmaps = false

    this.target = new THREE.WebGLRenderTarget(this.width, this.height, {
      minFilter: THREE.LinearFilter,
      magFilter: THREE.LinearFilter,
      format: THREE.RGBAFormat,
      type: THREE.UnsignedByteType,
      depthBuffer: true,
      stencilBuffer: false,
      depthTexture: this.depthTexture,
      samples: 0
    })

    this.postScene = new THREE.Scene()
    this.postCamera = new THREE.OrthographicCamera(-1, 1, 1, -1, 0, 1)
    this.postGeometry = new THREE.PlaneGeometry(2, 2)
    this.postMaterial = new THREE.ShaderMaterial({
      vertexShader: EDL_VERTEX_SHADER,
      fragmentShader: EDL_FRAGMENT_SHADER,
      depthTest: false,
      depthWrite: false,
      toneMapped: false,
      uniforms: {
        tDiffuse: { value: this.target.texture },
        tDepth: { value: this.depthTexture },
        uResolution: { value: new THREE.Vector2(this.width, this.height) },
        uCameraNear: { value: 0.1 },
        uCameraFar: { value: 500.0 },
        uEdlStrength: { value: options.strength ?? 1.2 },
        uEdlRadius: { value: options.radius ?? 1.5 }
      }
    })

    this.postMesh = new THREE.Mesh(this.postGeometry, this.postMaterial)
    this.postMesh.frustumCulled = false
    this.postScene.add(this.postMesh)
  }

  public setStrength(strength: number): void {
    this.postMaterial.uniforms.uEdlStrength.value = Math.max(0.0, Math.min(4.0, strength))
  }

  public getStrength(): number {
    return this.postMaterial.uniforms.uEdlStrength.value as number
  }

  public setRadius(radius: number): void {
    this.postMaterial.uniforms.uEdlRadius.value = Math.max(0.5, Math.min(4.0, radius))
  }

  public setSize(width: number, height: number, pixelRatio = 1): void {
    const nextW = Math.max(1, Math.floor(width * pixelRatio))
    const nextH = Math.max(1, Math.floor(height * pixelRatio))
    if (nextW === this.width && nextH === this.height) return

    this.width = nextW
    this.height = nextH
    this.target.setSize(nextW, nextH)
    ;(this.postMaterial.uniforms.uResolution.value as THREE.Vector2).set(nextW, nextH)
  }

  public render(
    renderer: THREE.WebGLRenderer,
    scene: THREE.Scene,
    camera: THREE.PerspectiveCamera,
    edlEnabled: boolean
  ): void {
    if (!edlEnabled) {
      renderer.setRenderTarget(null)
      renderer.render(scene, camera)
      return
    }

    this.postMaterial.uniforms.uCameraNear.value = camera.near
    this.postMaterial.uniforms.uCameraFar.value = camera.far

    // Pass 1: Render scene color + hardware depth into offscreen target
    renderer.setRenderTarget(this.target)
    renderer.clear(true, true, true)
    renderer.render(scene, camera)

    // Pass 2: Screen-space Eye-Dome Lighting composite to default framebuffer
    renderer.setRenderTarget(null)
    renderer.render(this.postScene, this.postCamera)
  }

  public dispose(): void {
    this.target.dispose()
    this.depthTexture.dispose()
    this.postGeometry.dispose()
    this.postMaterial.dispose()
  }
}
