import { readFile } from 'node:fs/promises';
import { test } from 'node:test';
import { initializeTestEnvironment, assertFails, assertSucceeds } from '@firebase/rules-unit-testing';
import { collection, doc, getDoc, getDocs, setDoc, deleteDoc } from 'firebase/firestore';

test('private areas, worksheets, and membership grants', async () => {
  const env = await initializeTestEnvironment({
    projectId: 'demo-mcbride-members',
    firestore: {rules: await readFile(new URL('./firestore.rules', import.meta.url), 'utf8')}
  });
  const member = (id, verified = true, provider = 'google.com') =>
    env.authenticatedContext(id, {email_verified: verified, firebase: {sign_in_provider: provider}}).firestore();
  const sheet = (db, area) => doc(db, 'areas', area, 'entries', 'worksheet');
  try {
    await env.withSecurityRulesDisabled(async context => {
      const db = context.firestore();
      for (const role of ['owner', 'friend']) await setDoc(doc(db, 'members', role), {role});
      for (const area of ['desk', 'workshop']) await setDoc(sheet(db, area), {worksheet: 'Example'});
    });
    const owner = member('owner'), friend = member('friend');
    for (const area of ['desk', 'workshop']) {
      await assertSucceeds(getDoc(sheet(owner, area)));
      for (const db of [env.unauthenticatedContext().firestore(), member('stranger'), member('owner', false), member('owner', true, 'password')]) {
        await assertFails(getDoc(sheet(db, area)));
      }
    }
    await assertSucceeds(getDoc(sheet(friend, 'workshop')));
    await assertFails(getDoc(sheet(friend, 'desk')));
    await assertFails(getDocs(collection(friend, 'areas', 'desk', 'entries')));
    await assertFails(setDoc(doc(friend, 'members', 'friend'), {role: 'owner'}));
    await env.withSecurityRulesDisabled(context => deleteDoc(doc(context.firestore(), 'members', 'friend')));
    await assertFails(getDoc(sheet(friend, 'workshop')));
  } finally { await env.cleanup(); }
});
