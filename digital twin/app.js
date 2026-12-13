// --- 1. SCÈNE ---
const scene = new THREE.Scene();
scene.background = new THREE.Color(0x333333); 

// --- 2. CAMÉRA ---
const camera = new THREE.PerspectiveCamera(75, window.innerWidth / window.innerHeight, 0.1, 10000);
camera.position.set(0, 10, 50); 
camera.lookAt(0, 0, 0);

// --- 3. RENDERER ---
const renderer = new THREE.WebGLRenderer({ antialias: true });
renderer.setSize(window.innerWidth, window.innerHeight);
renderer.setPixelRatio(window.devicePixelRatio);
document.body.appendChild(renderer.domElement);

// --- 4. CONTRÔLES ---
const controls = new THREE.OrbitControls(camera, renderer.domElement);
controls.enableDamping = true;
controls.dampingFactor = 0.05;
controls.target.set(0, 1, 0);
controls.update();

// --- 5. LUMIÈRES ---
const ambientLight = new THREE.AmbientLight(0xffffff, 0.6);
scene.add(ambientLight);

const dirLight = new THREE.DirectionalLight(0xffffff, 1.0);
dirLight.position.set(5, 10, 7);
scene.add(dirLight);

// --- 6. VARIABLES GLOBALES ---
const loader = new THREE.GLTFLoader(); // Déclaré une seule fois ici
let hexapodModel = null;
let screenMesh = null;
let boneModel = null;

// --- 7. CHARGEMENT DES MODÈLES ---
loader.load('room.glb', (gltf) => {
    scene.add(gltf.scene);
    gltf.scene.scale.set(10, 10, 15);
    cadrerEcran(gltf.scene);
    console.log("Salle chargée !");
    

    // 3. Charger l'hexapode pour la salle (le vrai)
    loader.load('hexapod.glb', (hexGltf) => {
        hexapodModel = hexGltf.scene;
        hexapodModel.position.set(0, 0.5, 0); 
        scene.add(hexapodModel);
    });

    // 4. Charger une COPIE de l'hexapode pour l'écran (le "digital twin" projeté)
        // L'hexapode "virtuel" (sur le grand écran mural)
        // L'hexapode "virtuel" (pour le grand écran mural)
    loader.load('hexapod.glb', (screenGltf) => {
        boneModel = screenGltf.scene;
        
        // ⚠️ À AJUSTER : Position devant le grand écran
        // X = 0 (centré), Y = 3 (hauteur de l'écran), Z = -9.8 (juste devant le mur)
        boneModel.position.set(50, 50, -10); 
        
        // On le tourne pour qu'il fasse face à la caméra
        boneModel.rotation.y = 30; 
        
        // Taille (ajuste pour qu'il rentre dans l'écran)
        boneModel.scale.set(0.5, 0.5, 0.5); 
        
        boneModel.visible = false; 
        scene.add(boneModel);
    });
}, undefined, (error) => {
    console.error("Erreur chargement salle:", error);
});

function cadrerEcran(room) {
    room.updateMatrixWorld(true);
    let best = null, bestArea = 0;

    room.traverse((obj) => {
        if (!obj.isMesh) return;
        const mats = [].concat(obj.material);
        if (!mats.some(m => m.map || m.emissiveMap)) return; // l'écran a une image

        const box = new THREE.Box3().setFromObject(obj);
        const size = box.getSize(new THREE.Vector3());
        const center = box.getCenter(new THREE.Vector3());

        // mur de droite : objet plat en X, du côté x > 0
        if (center.x <= 0 || size.x > 0.2 * Math.min(size.y, size.z)) return;

        if (size.y * size.z > bestArea) {
            bestArea = size.y * size.z;
            best = { name: obj.name, size, center };
        }
    });

    if (!best) return console.warn("Écran non trouvé");

    const tan = Math.tan(THREE.MathUtils.degToRad(camera.fov / 2));
    const distance = 1.15 * Math.max(
        best.size.y / (2 * tan),
        best.size.z / (2 * tan * camera.aspect)
    );

    cameraTargets.screen.target.copy(best.center);
    cameraTargets.screen.pos.copy(best.center);
    cameraTargets.screen.pos.x -= distance;
    console.log("Écran trouvé :", best.name, best.center);

    const h = best.size.y * 0.9;
const w = Math.min(h * 4 / 3, best.size.z * 0.95);
screenMesh = new THREE.Mesh(
    new THREE.PlaneGeometry(w, h),
    new THREE.MeshBasicMaterial({ map: videoTexture })
);
screenMesh.position.copy(best.center);
screenMesh.position.x -= best.size.x / 2 + 0.05;
screenMesh.rotation.y = -Math.PI / 2;
screenMesh.visible = false;
scene.add(screenMesh);
}

// --- 8. ANIMATION DE LA CAMÉRA ---
const cameraTargets = {
    room: { pos: new THREE.Vector3(0, 10, 50), target: new THREE.Vector3(0, 1, 0) },
    
    // ⚠️ À AJUSTER : La caméra se place devant le grand écran
    // On la met un peu en arrière (Z = 5) et à hauteur de l'écran (Y = 3)
    screen: { pos: new THREE.Vector3(0, 3, 5), target: new THREE.Vector3(0, 3, -10) }
};

let isAnimatingCamera = false;
let animationStartPos = new THREE.Vector3();
let animationStartTarget = new THREE.Vector3();
let animationEndPos = new THREE.Vector3();
let animationEndTarget = new THREE.Vector3();
let animationProgress = 0;

function moveCameraTo(viewName) {
    const view = cameraTargets[viewName];
    if (!view) return;
    
    animationStartPos.copy(camera.position);
    animationStartTarget.copy(controls.target);
    animationEndPos.copy(view.pos);
    animationEndTarget.copy(view.target);
    
    isAnimatingCamera = true;
    animationProgress = 0;
}

// --- 9. BOUCLE DE RENDU ---
function animate() {
    requestAnimationFrame(animate);
    
    if (isAnimatingCamera) {
        animationProgress += 0.05;
        if (animationProgress >= 1) {
            animationProgress = 1;
            isAnimatingCamera = false;
        }
        const t = animationProgress * animationProgress * (3 - 2 * animationProgress);
        camera.position.lerpVectors(animationStartPos, animationEndPos, t);
        controls.target.lerpVectors(animationStartTarget, animationEndTarget, t);
    }
    
    controls.update(); 
    renderer.render(scene, camera);
}
animate();

// --- 10. REDIMENSIONNEMENT ---
window.addEventListener('resize', () => {
    camera.aspect = window.innerWidth / window.innerHeight;
    camera.updateProjectionMatrix();
    renderer.setSize(window.innerWidth, window.innerHeight);
});

const SERVER = 'http://localhost:5000';
const img = new Image();
img.crossOrigin = 'anonymous';
const videoTexture = new THREE.Texture(img);
videoTexture.minFilter = THREE.LinearFilter;
videoTexture.generateMipmaps = false;
let cameraActive = false;
let retry;

let session = 0;

function demanderImage(id = session) {
    if (!cameraActive || id !== session) return;
    const frame = new Image();
    frame.crossOrigin = 'anonymous';
    frame.onload = () => {
        if (!cameraActive || id !== session || !screenMesh) return;
        videoTexture.image = frame;
        videoTexture.needsUpdate = true;
        screenMesh.visible = true;
        retry = setTimeout(() => demanderImage(id), 100); // ~10 images/s max
    };
    frame.onerror = () => {
        if (id === session) retry = setTimeout(() => demanderImage(id), 1000);
    };
    frame.src = `${SERVER}/frame?t=${Date.now()}`;
}

document.getElementById('btn-focus-screen').onclick = () => {
    moveCameraTo('screen');
    if (cameraActive) return;
    cameraActive = true;
    session++;
    demanderImage();
};

document.getElementById('btn-focus-ortho').onclick = () => {
    moveCameraTo('room');
    cameraActive = false;
    clearTimeout(retry);
    if (screenMesh) screenMesh.visible = false;
    fetch(`${SERVER}/stop`).catch(() => {});
};

document.getElementById('btn-focus-ortho').onclick = () => {
    moveCameraTo('room');
    if (boneModel) boneModel.visible = false;
};

// ==========================================
// --- 12. CONNEXION ROS 2 (ROSBridge) ---
// ==========================================
const ros = new ROSLIB.Ros({ url: 'ws://localhost:9090' });

ros.on('connection', () => {
    const badge = document.getElementById('status-badge');
    badge.innerText = 'Connecté';
    badge.style.background = '#dcfce7';
    badge.style.color = '#166534';
});

ros.on('error', () => {
    const badge = document.getElementById('status-badge');
    badge.innerText = 'Erreur ROS';
    badge.style.background = '#fee2e2';
    badge.style.color = '#991b1b';
});

ros.on('close', () => {
    const badge = document.getElementById('status-badge');
    badge.innerText = 'Déconnecté';
    badge.style.background = '#e5e7eb';
    badge.style.color = '#374151';
});

// --- 13. ENVOYER DES COMMANDES ---
const buttonTopic = new ROSLIB.Topic({
    ros: ros, name: '/ortho/button', messageType: 'std_msgs/msg/String'
});

document.getElementById('btn-start').onclick = () => {
    console.log("Bouton Démarrer cliqué, envoi au Gateway...");
    
    // 1. On prévient le Gateway de démarrer la session
    fetch('http://localhost:8000/api/start_session', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ 
            trial_id: 'ORTHO-20261201-001', // ID de session
            max_iterations: 5 
        })
    })
    .then(response => response.json())
    .then(data => {
        console.log("Gateway a répondu:", data);
        // 2. Une fois que le Gateway a lancé l'action, on envoie le START physique
        // (Car le Gateway ne fait qu'envoyer le goal, il attend le START pour planifier)
        buttonTopic.publish(new ROSLIB.Message({ data: 'START' }));
    })
    .catch(error => {
        console.error("Erreur avec le Gateway:", error);
        alert("Impossible de contacter le Gateway. Est-il bien lancé sur le port 8000 ?");
    });
};
document.getElementById('btn-stop').onclick = () => buttonTopic.publish(new ROSLIB.Message({ data: 'STOP' }));


document.getElementById('btn-validate').onclick = () => {
    const request = new ROSLIB.ServiceRequest({ decision: 'VALIDER' });
    decisionService.callService(request, (result) => console.log('Décision envoyée:', result));
};

// --- 14. RECEVOIR L'ÉTAT ---
const stateTopic = new ROSLIB.Topic({
    ros: ros, name: '/ortho/state', messageType: 'std_msgs/msg/String'
});

stateTopic.subscribe((message) => {
    const badge = document.getElementById('status-badge');
    badge.innerText = message.data;
});

// --- RÉCEPTION DES INFOS WF1 ---
const sessionTopic = new ROSLIB.Topic({
    ros: ros, name: '/ortho/workflow_session', messageType: 'std_msgs/msg/String'
});
sessionTopic.subscribe((msg) => {
    try {
        const data = JSON.parse(msg.data);
        if (data.session_id) document.getElementById('wf-session').innerText = data.session_id;
        if (data.session_status) document.getElementById('wf-status').innerText = data.session_status;
    } catch(e) { console.warn("Erreur JSON session", e); }
});

const framesTopic = new ROSLIB.Topic({
    ros: ros, name: '/ortho/workflow_frames', messageType: 'std_msgs/msg/String'
});
framesTopic.subscribe((msg) => {
    document.getElementById('wf-frames').innerText = msg.data;
});

// --- ENVOI DES DÉCISIONS (WF2) ---
const decisionService = new ROSLIB.Service({
    ros: ros, name: '/ortho/decision', serviceType: 'orthoalign_interfaces/srv/Decision'
});

function sendDecision(decision) {
    decisionService.callService(new ROSLIB.ServiceRequest({ decision: decision }), (res) => {
        console.log('Décision envoyée:', res);
    });
}

document.getElementById('btn-validate').onclick = () => sendDecision('VALIDER');
document.getElementById('btn-reject').onclick = () => sendDecision('REJETER');
document.getElementById('btn-cancel').onclick = () => sendDecision('ANNULER');
