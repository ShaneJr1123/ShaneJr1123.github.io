import { initializeApp } from 'https://www.gstatic.com/firebasejs/11.10.0/firebase-app.js';
import { getAuth, GoogleAuthProvider, signInWithPopup, signOut, onAuthStateChanged } from 'https://www.gstatic.com/firebasejs/11.10.0/firebase-auth.js';
import { getFirestore, collection, doc, onSnapshot } from 'https://www.gstatic.com/firebasejs/11.10.0/firebase-firestore.js';

const status = document.querySelector('#status');
const areas = document.querySelector('#areas');
const login = document.querySelector('#login');
const logout = document.querySelector('#logout');
const element = (tag, text) => {
  const node = document.createElement(tag);
  node.textContent = text;
  return node;
};

function renderEntry(snapshot) {
  const { title, body, worksheet } = snapshot.data();
  const article = element('article', '');
  article.append(element('h3', title), element('p', body));
  if (typeof worksheet === 'string') {
    const download = element('button', 'Download worksheet');
    download.onclick = () => {
      const url = URL.createObjectURL(new Blob([worksheet], { type: 'text/plain;charset=utf-8' }));
      const link = element('a', '');
      link.href = url;
      link.download = 'worksheet.txt';
      link.click();
      setTimeout(() => URL.revokeObjectURL(url), 1000);
    };
    article.append(download);
  }
  return article;
}

async function start() {
  if (!window.isSecureContext) throw new Error('HTTPS required');
  const app = initializeApp({
    apiKey: 'AIzaSyA7Oz5oS8eiQWxPc53xn7q0BV2_in6Rutw',
    authDomain: 'mcbride-labs-members.firebaseapp.com',
    projectId: 'mcbride-labs-members',
    appId: '1:642221050908:web:b85a108b6760acdec163d9'
  });
  const auth = getAuth(app);
  const db = getFirestore(app);
  let stopMember = () => {};
  let subscriptions = [];
  let revision = 0;
  function clearAreas() {
    subscriptions.forEach(stop => stop());
    subscriptions = [];
    areas.replaceChildren();
  }
  login.onclick = async () => {
    try { await signInWithPopup(auth, new GoogleAuthProvider()); }
    catch { status.textContent = 'Sign-in did not finish. Try again.'; }
  };
  logout.onclick = () => signOut(auth).catch(() => {status.textContent = 'Sign-out failed. Try again.';});
  onAuthStateChanged(auth, user => {
    const active = ++revision;
    stopMember();
    clearAreas();
    login.hidden = Boolean(user);
    logout.hidden = !user;
    status.textContent = user ? 'Checking access…' : 'Use your invited Google account to continue.';
    if (!user) return;
    stopMember = onSnapshot(doc(db, 'members', user.uid), { includeMetadataChanges: true }, member => {
      if (active !== revision) return;
      clearAreas();
      if (member.metadata.fromCache) {status.textContent = 'Checking access…'; return;}
      const role = member.data()?.role;
      if (!['owner','friend'].includes(role)) {status.textContent = 'This account has no member access.'; return;}
      status.textContent = 'Signed in as ' + user.email;
      for (const area of role === 'owner' ? ['workshop','desk'] : ['workshop']) {
        const section = element('section','');
        const entries = element('div','Checking entries…');
        section.append(element('h2', area === 'desk' ? 'Private Desk' : 'Workshop'), entries);
        areas.append(section);
        subscriptions.push(onSnapshot(collection(db,'areas',area,'entries'), { includeMetadataChanges: true }, result => {
          if (result.metadata.fromCache) {entries.replaceChildren(); return;}
          entries.replaceChildren(...result.docs.map(renderEntry));
          if (result.empty) entries.textContent = 'No entries yet.';
        }, () => { entries.textContent = 'Entries unavailable.'; }));
      }
    }, () => {if (active === revision) {clearAreas();status.textContent = 'Member access unavailable.';}});
  });
}
start().catch(() => {status.textContent = 'Member sign-in is currently unavailable.';});
