'use strict';

const { test } = require('node:test');
const assert = require('node:assert/strict');
const run = require('./run.js');

// ---------------------------------------------------------------------------
// Fake github, context and core
// ---------------------------------------------------------------------------

const REPO = { owner: 'acme-org', repo: 'scb' };

let nextId = 5000;
function rel(tag, { draft = false, prerelease = false, id } = {}) {
  const releaseId = id === undefined ? nextId++ : id;
  return { id: releaseId, tag_name: tag, draft, prerelease };
}

// getReleaseByTag answers 404 (numeric .status) unless a published Release of the tag is configured.
// A draft counts as none.
function notFound() {
  const error = new Error('Not Found');
  error.status = 404;
  return error;
}

// Knobs of the fake (all optional, defaults reproduce the plain behaviour):
//   list            Releases returned by paginate(listReleases).
//   tagLookup       getReleaseByTag result. undefined: computed from list (published Release of the tag, else 404);
//                   a Release object: returned as is; null: forced 404.
//   tagLookupError  numeric status (e.g. 500): getReleaseByTag throws an Error with that .status.
//   tagLookupNetworkError  true: getReleaseByTag throws an Error without .status.
//   listError, createError, updateError  paginate, createRelease and updateRelease throw an Error with this numeric
//                   .status; null: an Error without .status (network error); undefined: no error.
function apiError(status) {
  const error = new Error(status === null ? 'Network failure' : `API failed with ${status}`);
  if (status !== null) {
    error.status = status;
  }
  return error;
}

function makeFake(
  list,
  { tagLookup, tagLookupError, tagLookupNetworkError = false, listError, createError, updateError } = {},
) {
  const calls = { listReleases: [], getReleaseByTag: [], createRelease: [], updateRelease: [] };
  const listReleases = () => {};
  const github = {
    paginate: async (fn, params) => {
      assert.equal(fn, listReleases);
      if (listError !== undefined) {
        calls.listReleases.push(params);
        throw apiError(listError);
      }
      calls.listReleases.push(params);
      return list.map((r) => ({ ...r }));
    },
    rest: {
      repos: {
        listReleases,
        getReleaseByTag: async (params) => {
          calls.getReleaseByTag.push(params);
          if (tagLookupNetworkError) {
            throw apiError(null);
          }
          if (tagLookupError !== undefined) {
            const error = new Error(`Lookup failed with ${tagLookupError}`);
            error.status = tagLookupError;
            throw error;
          }
          const found =
            tagLookup === undefined ? list.find((r) => r.tag_name === params.tag && !r.draft) : tagLookup;
          if (!found) {
            throw notFound();
          }
          return { data: found };
        },
        createRelease: async (params) => {
          calls.createRelease.push(params);
          if (createError !== undefined) {
            throw apiError(createError);
          }
          return { data: { id: 9001, tag_name: params.tag_name, draft: false, prerelease: params.prerelease } };
        },
        updateRelease: async (params) => {
          calls.updateRelease.push(params);
          if (updateError !== undefined) {
            throw apiError(updateError);
          }
          const old = list.find((r) => r.id === params.release_id);
          return {
            data: {
              id: params.release_id,
              tag_name: old ? old.tag_name : '',
              draft: false,
              prerelease: old ? old.prerelease : false,
            },
          };
        },
      },
    },
  };
  const outputs = {};
  const failures = [];
  const infos = [];
  const core = {
    setOutput: (name, value) => {
      outputs[name] = value;
    },
    setFailed: (message) => {
      failures.push(message);
    },
    info: (message) => {
      infos.push(message);
    },
  };
  return { github, context: { repo: REPO }, core, calls, outputs, failures, infos };
}

async function runRelease(tag, list, options = {}) {
  const fake = makeFake(list, options);
  await run({ github: fake.github, context: fake.context, core: fake.core, mode: 'release', tag });
  return fake;
}

async function runReassert(
  tag,
  list,
  { releaseAction = 'skip', releaseId = '', releasePrerelease = '' } = {},
  options = {},
) {
  const fake = makeFake(list, options);
  await run({
    github: fake.github,
    context: fake.context,
    core: fake.core,
    mode: 'reassert',
    tag,
    releaseAction,
    releaseId,
    releasePrerelease,
  });
  return fake;
}

// ---------------------------------------------------------------------------
// Group C: characterization of run.js on head
// ---------------------------------------------------------------------------

test('C1: plain highest tag without a Release is created as Latest (R-A2 (a))', async () => {
  // Measured: created with generated notes, Latest v3.0.0. name and make_latest type: code reading, not measured.
  const fake = await runRelease('v3.0.0', []);
  assert.equal(fake.calls.createRelease.length, 1);
  assert.equal(fake.calls.updateRelease.length, 0);
  const payload = fake.calls.createRelease[0];
  assert.equal(payload.tag_name, 'v3.0.0');
  assert.equal(payload.prerelease, false);
  assert.equal(payload.make_latest, 'true');
  assert.equal(payload.generate_release_notes, true);
  assert.equal(payload.name, 'v3.0.0');
});

test('C2: suffix tag is created as a pre-release and never Latest (code reading, not measured)', async () => {
  const fake = await runRelease('v3.9.0-rc1', [rel('v3.8.0')]);
  assert.equal(fake.calls.createRelease.length, 1);
  const payload = fake.calls.createRelease[0];
  assert.equal(payload.prerelease, true);
  assert.equal(payload.make_latest, 'false');
});

test('C3: lower version never takes Latest on create (R-A2 (d); payload value from code reading)', async () => {
  const fake = await runRelease('v3.0.5', [rel('v3.1.0')]);
  assert.equal(fake.calls.createRelease.length, 1);
  assert.equal(fake.calls.createRelease[0].make_latest, 'false');
});

test('C4: prod tag is created without Latest and with generated notes (code reading, not measured)', async () => {
  const fake = await runRelease('prod/acme/v0.1.0', []);
  assert.equal(fake.calls.createRelease.length, 1);
  const payload = fake.calls.createRelease[0];
  assert.equal(payload.make_latest, 'false');
  assert.equal(payload.generate_release_notes, true);
});

test('C5: plain-tag draft is published with draft and make_latest only (R-A2 (b))', async () => {
  // Measured: one Release for the tag. Exact key set of the payload: code reading, not measured.
  const draft = rel('v3.1.0', { draft: true, id: 777 });
  const fake = await runRelease('v3.1.0', [draft]);
  assert.equal(fake.calls.createRelease.length, 0);
  assert.equal(fake.calls.updateRelease.length, 1);
  const payload = fake.calls.updateRelease[0];
  assert.equal(payload.release_id, 777);
  assert.equal(payload.draft, false);
  assert.equal(payload.make_latest, 'true');
  assert.deepEqual(Object.keys(payload).sort(), ['draft', 'make_latest', 'owner', 'release_id', 'repo']);
});

test('C6: prod draft is published with draft false and make_latest false only', async () => {
  // Expectation from code reading, not measured.
  const draft = rel('prod/acme/v0.1.0', { draft: true, id: 778 });
  const fake = await runRelease('prod/acme/v0.1.0', [draft]);
  assert.equal(fake.calls.createRelease.length, 0);
  assert.equal(fake.calls.updateRelease.length, 1);
  const payload = fake.calls.updateRelease[0];
  assert.equal(payload.release_id, 778);
  assert.equal(payload.draft, false);
  assert.equal(payload.make_latest, 'false');
  assert.deepEqual(Object.keys(payload).sort(), ['draft', 'make_latest', 'owner', 'release_id', 'repo']);
});

test('C7: a published Release of the tag is skipped (R-A2 (c): release_action skip)', async () => {
  const fake = await runRelease('v3.2.0', [rel('v3.2.0')]);
  assert.equal(fake.calls.createRelease.length, 0);
  assert.equal(fake.calls.updateRelease.length, 0);
  assert.equal(fake.outputs.action, 'skip');
});

test('C8: reassert sets Latest on the highest published version (R-A2 (e))', async () => {
  // Measured: Latest returned to the highest version. Call shape: code reading, not measured.
  const list = [rel('v3.2.0', { id: 321 }), rel('v3.1.5', { id: 315 })];
  const fake = await runReassert('v3.1.5', list, { releaseAction: 'skip' });
  assert.equal(fake.calls.updateRelease.length, 1);
  const payload = fake.calls.updateRelease[0];
  assert.equal(payload.release_id, 321);
  assert.equal(payload.make_latest, 'true');
  assert.equal(fake.failures.length, 0);
});

test('C9: reassert never gives Latest to a prod Release (code reading, not measured)', async () => {
  const list = [rel('prod/acme/v1.0.0', { id: 100 }), rel('v3.8.0', { id: 380 })];
  const fake = await runReassert('prod/acme/v1.0.0', list, { releaseAction: 'skip' });
  assert.equal(fake.calls.updateRelease.length, 1);
  assert.equal(fake.calls.updateRelease[0].release_id, 380);
  assert.equal(fake.calls.updateRelease[0].make_latest, 'true');
});

test('C10: release step outputs for create, publish and skip (create: R-A2 (j))', async () => {
  // Create measured; publish, skip and the prerelease output: code reading, not measured.
  const created = await runRelease('v3.0.0', []);
  assert.equal(created.outputs.action, 'create');
  assert.equal(created.outputs.release_id, '9001');
  assert.equal(created.outputs.prerelease, 'false');

  const published = await runRelease('v3.1.0', [rel('v3.1.0', { draft: true, id: 777 })]);
  assert.equal(published.outputs.action, 'publish');
  assert.equal(published.outputs.release_id, '777');
  assert.equal(published.outputs.prerelease, 'false');

  const skipped = await runRelease('v3.2.0', [rel('v3.2.0')]);
  assert.equal(skipped.outputs.action, 'skip');
});

// ---------------------------------------------------------------------------
// Group W: defects of run.js (U6a)
// ---------------------------------------------------------------------------

test('W1: reassert after create/publish gives Latest to this Release ' +
  'when the list holds it as a stale draft', async () => {
  const list = [rel('v3.9.0', { draft: true, id: 900 }), rel('v3.8.0', { id: 380 })];
  const fake = await runReassert('v3.9.0', list, {
    releaseAction: 'publish',
    releaseId: '900',
    releasePrerelease: 'false',
  });
  assert.equal(fake.calls.updateRelease.length, 1);
  assert.equal(fake.calls.updateRelease[0].release_id, 900);
  assert.equal(fake.calls.updateRelease[0].make_latest, 'true');
});

test('W2: reassert with the get-by-tag fallback gives Latest to this Release ' +
  'when the list holds it as a stale draft', async () => {
  const list = [rel('v3.9.0', { draft: true, id: 900 }), rel('v3.8.0', { id: 380 })];
  const published = rel('v3.9.0', { id: 900 });
  const fake = await runReassert('v3.9.0', list, { releaseAction: 'skip' }, { tagLookup: published });
  assert.equal(fake.calls.updateRelease.length, 1);
  assert.equal(fake.calls.updateRelease[0].release_id, 900);
  assert.equal(fake.calls.updateRelease[0].make_latest, 'true');
});

test('W3: release mode skips when the list lacks the Release but the tag lookup finds it published', async () => {
  const published = rel('v3.9.0', { id: 900 });
  const fake = await runRelease('v3.9.0', [rel('v3.8.0')], { tagLookup: published });
  assert.equal(fake.calls.createRelease.length, 0);
  assert.equal(fake.outputs.action, 'skip');
});

test('W4: release mode creates once with the usual payload when the tag lookup finds nothing', async () => {
  const fake = await runRelease('v3.9.0', [rel('v3.8.0')]);
  assert.equal(fake.calls.createRelease.length, 1);
  const payload = fake.calls.createRelease[0];
  assert.equal(payload.tag_name, 'v3.9.0');
  assert.equal(payload.name, 'v3.9.0');
  assert.equal(payload.draft, false);
  assert.equal(payload.prerelease, false);
  assert.equal(payload.generate_release_notes, true);
  assert.equal(payload.make_latest, 'true');
  assert.equal(fake.failures.length, 0);
});

test('W5: release mode fails and creates nothing when the tag lookup errors with 500', async () => {
  const fake = await runRelease('v3.9.0', [rel('v3.8.0')], { tagLookupError: 500 });
  assert.equal(fake.failures.length, 1);
  assert.match(fake.failures[0], /^could not look up the Release of v3\.9\.0: /);
  assert.equal(fake.outputs.action, 'fail');
  assert.equal(fake.outputs.release_id, '');
  assert.equal(fake.outputs.prerelease, '');
  assert.equal(fake.calls.createRelease.length, 0);
});

test('W6: publishing a draft sends prerelease true for a suffix tag and no prerelease otherwise', async () => {
  const suffix = await runRelease('v3.9.0-rc1', [
    rel('v3.8.0'),
    rel('v3.9.0-rc1', { draft: true, id: 901 }),
  ]);
  assert.equal(suffix.calls.updateRelease.length, 1);
  const suffixPayload = suffix.calls.updateRelease[0];
  assert.equal(suffixPayload.release_id, 901);
  assert.equal(suffixPayload.prerelease, true);
  assert.equal(suffixPayload.draft, false);
  assert.equal(suffixPayload.make_latest, 'false');

  const plain = await runRelease('v3.9.0', [rel('v3.8.0'), rel('v3.9.0', { draft: true, id: 902 })]);
  assert.equal(plain.calls.updateRelease.length, 1);
  assert.equal('prerelease' in plain.calls.updateRelease[0], false);

  const prod = await runRelease('prod/acme/v0.1.0', [rel('prod/acme/v0.1.0', { draft: true, id: 903 })]);
  assert.equal(prod.calls.updateRelease.length, 1);
  assert.equal('prerelease' in prod.calls.updateRelease[0], false);
});

test('W7: reassert keeps a pre-release-flagged Release from taking Latest ' +
  '(prerelease output of the release job)', async () => {
  const list = [rel('v3.8.0', { id: 380 }), rel('v3.9.0', { draft: true, id: 900 })];
  const flagged = await runReassert('v3.9.0', list, {
    releaseAction: 'publish',
    releaseId: '900',
    releasePrerelease: 'true',
  });
  assert.equal(flagged.calls.updateRelease.length, 1);
  assert.equal(flagged.calls.updateRelease[0].release_id, 380);
  assert.equal(flagged.calls.updateRelease[0].make_latest, 'true');

  const plain = await runReassert('v3.9.0', list, {
    releaseAction: 'publish',
    releaseId: '900',
    releasePrerelease: 'false',
  });
  assert.equal(plain.calls.updateRelease.length, 1);
  assert.equal(plain.calls.updateRelease[0].release_id, 900);
});

// ---------------------------------------------------------------------------
// Group G: fault injection and coverage gaps (U6d)
// ---------------------------------------------------------------------------

const { decideAction } = require('./release-handling.js');

// A numeric status, or null for an error without .status (network error).
const FAILURES = [404, 422, 500, null];

function invoke(fake, args) {
  return run({ github: fake.github, context: fake.context, core: fake.core, ...args });
}

function rejectsWith(promise, status) {
  return assert.rejects(promise, (error) => {
    assert.equal(error.status, status === null ? undefined : status);
    return true;
  });
}

function assertNoGithubCalls(fake) {
  for (const [name, recorded] of Object.entries(fake.calls)) {
    assert.equal(recorded.length, 0, name);
  }
}

test('G1: release mode aborts without any write when the list fails (list failure, run.js:25)', async () => {
  for (const status of FAILURES) {
    const fake = makeFake([], { listError: status });
    await rejectsWith(invoke(fake, { mode: 'release', tag: 'v3.9.0' }), status);
    assert.equal(fake.calls.getReleaseByTag.length, 0);
    assert.equal(fake.calls.createRelease.length, 0);
    assert.equal(fake.calls.updateRelease.length, 0);
    assert.deepEqual(fake.outputs, {});
    assert.equal(fake.failures.length, 0);
  }
});

test('G2: reassert mode rejects when the list fails (list failure in reassert, run.js:76)', async () => {
  for (const status of FAILURES) {
    const fake = makeFake([], { listError: status });
    await rejectsWith(invoke(fake, { mode: 'reassert', tag: 'v3.9.0', releaseAction: 'skip', releaseId: '' }), status);
    assert.equal(fake.calls.updateRelease.length, 0);
    assert.equal(fake.calls.getReleaseByTag.length, 0);
    assert.equal(fake.failures.length, 0);
  }
});

test('G3: release mode creates when the repository has no Release (empty list)', async () => {
  const fake = await runRelease('v3.9.0', []);
  assert.equal(fake.calls.createRelease.length, 1);
  assert.equal(fake.outputs.action, 'create');
});

test('G4: reassert mode with an empty list has no Latest target (run.js:96-99)', async () => {
  const fake = await runReassert('v3.9.0', [], { releaseAction: 'skip' });
  assert.ok(fake.infos.includes('No Latest target'));
  assert.equal(fake.calls.updateRelease.length, 0);
  assert.equal(fake.failures.length, 0);
});

test('G5: release mode fails on a lookup error other than 404 (run.js:41-46)', async () => {
  for (const status of [403, 422, null]) {
    const options = status === null ? { tagLookupNetworkError: true } : { tagLookupError: status };
    const fake = await runRelease('v3.9.0', [rel('v3.8.0')], options);
    assert.equal(fake.failures.length, 1);
    assert.match(fake.failures[0], /^could not look up the Release of v3\.9\.0: /);
    assert.equal(fake.outputs.action, 'fail');
    assert.equal(fake.outputs.release_id, '');
    assert.equal(fake.outputs.prerelease, '');
    assert.equal(fake.calls.createRelease.length, 0);
  }
});

test('G6: a failing create rejects and leaves the outputs unset (create failure)', async () => {
  for (const status of [422, 500]) {
    const fake = makeFake([rel('v3.8.0')], { createError: status });
    await rejectsWith(invoke(fake, { mode: 'release', tag: 'v3.9.0' }), status);
    assert.equal(fake.calls.createRelease.length, 1);
    assert.equal(fake.calls.updateRelease.length, 0);
    assert.deepEqual(fake.outputs, {});
  }
});

test('G7: a failing publish rejects and leaves the outputs unset (publish failure)', async () => {
  for (const status of [404, 422, 500]) {
    const fake = makeFake([rel('v3.9.0', { draft: true, id: 900 }), rel('v3.8.0')], { updateError: status });
    await rejectsWith(invoke(fake, { mode: 'release', tag: 'v3.9.0' }), status);
    assert.equal(fake.calls.updateRelease.length, 1);
    assert.equal(fake.calls.createRelease.length, 0);
    assert.deepEqual(fake.outputs, {});
  }
});

test('G8: reassert falls back to the highest published version on a 404 lookup (run.js:91-93)', async () => {
  const list = [
    rel('v3.9.0', { id: 900 }),
    rel('v3.8.0', { id: 380 }),
    rel('v4.0.0-rc1', { prerelease: true, id: 401 }),
    rel('v5.0.0', { draft: true, id: 500 }),
    rel('prod/acme/v9.0.0', { id: 99 }),
  ];
  const fake = await runReassert('v3.9.0', list, { releaseAction: 'skip' }, { tagLookup: null });
  assert.equal(fake.infos.length, 1);
  assert.ok(fake.infos[0].startsWith('No published Release for v3.9.0: '));
  assert.equal(fake.calls.updateRelease.length, 1);
  assert.equal(fake.calls.updateRelease[0].release_id, 900);
  assert.equal(fake.calls.updateRelease[0].make_latest, 'true');
  assert.equal(fake.failures.length, 0);
});

test('G9: reassert rejects after one call when the final Latest update fails (run.js:101)', async () => {
  for (const status of [404, 422, 500]) {
    const fake = makeFake([rel('v3.2.0', { id: 321 })], { updateError: status });
    await rejectsWith(
      invoke(fake, { mode: 'reassert', tag: 'v3.2.0', releaseAction: 'skip', releaseId: '' }),
      status,
    );
    assert.equal(fake.calls.updateRelease.length, 1);
    assert.equal(fake.failures.length, 0);
  }
});

test('G10: release mode fails on two drafts of the tag (Q7, run.js:26-28)', async () => {
  const list = [rel('v3.9.0', { draft: true, id: 900 }), rel('v3.9.0', { draft: true, id: 901 })];
  const fake = await runRelease('v3.9.0', list);
  assert.deepEqual(fake.failures, [decideAction('v3.9.0', list).reason]);
  assert.equal(fake.outputs.action, 'fail');
  assert.equal(fake.calls.createRelease.length, 0);
  assert.equal(fake.calls.updateRelease.length, 0);
});

test('G11: reassert fails when create or publish reports no Release id (run.js:78-81)', async () => {
  for (const action of ['create', 'publish']) {
    const fake = await runReassert('v3.9.0', [rel('v3.8.0')], { releaseAction: action, releaseId: '' });
    assert.deepEqual(fake.failures, [`the release job reported ${action} without a Release id`]);
    assert.equal(fake.calls.updateRelease.length, 0);
    assert.equal(fake.calls.getReleaseByTag.length, 0);
  }
});

test('G12: parse mode classifies the tag and fails only an invalid one (run.js:9-15, 106)', async () => {
  const bad = makeFake([]);
  await invoke(bad, { mode: 'parse', tag: 'v3.9' });
  assert.equal(bad.outputs.cls, 'invalid');
  assert.equal(bad.failures.length, 1);
  assert.notEqual(bad.failures[0], '');
  assertNoGithubCalls(bad);

  const expected = { 'v3.8.0': 'v', 'v3.4.0-rc1-fat': 'v-suffix', 'prod/acme/v0.1.0': 'prod' };
  for (const [tag, cls] of Object.entries(expected)) {
    const fake = makeFake([]);
    await invoke(fake, { mode: 'parse', tag });
    assert.equal(fake.outputs.cls, cls);
    assert.equal(fake.failures.length, 0);
    assertNoGithubCalls(fake);
  }
});

test('G13: an unknown or undefined mode fails without calling github (run.js:111-113)', async () => {
  for (const mode of ['foo', undefined]) {
    const fake = makeFake([]);
    await invoke(fake, { mode, tag: 'v3.9.0' });
    assert.deepEqual(fake.failures, [`unknown mode '${mode}'`]);
    assertNoGithubCalls(fake);
  }
});

test('G15: reassert fails and sends no Latest update when the tag lookup fails with anything but 404 (Q20, run.js:91-93)', async () => {
  const list = [rel('v3.9.0', { draft: true, id: 900 }), rel('v3.8.0', { id: 380 })];
  for (const options of [{ tagLookupError: 500 }, { tagLookupError: 403 }, { tagLookupNetworkError: true }]) {
    const fake = await runReassert('v3.9.0', list, { releaseAction: 'skip', releaseId: '' }, options);
    assert.equal(fake.failures.length, 1);
    assert.match(fake.failures[0], /could not look up the Release of v3\.9\.0/);
    assert.equal(fake.calls.updateRelease.length, 0);
  }
});

// Group PO: parse mode outputs of id and version (unit A-1)

test('PO1: parse mode outputs cls, id and version of a prod tag', async () => {
  const fake = makeFake([]);
  await invoke(fake, { mode: 'parse', tag: 'prod/pj-paco-xxxx-joint-1/v0.1.0' });
  assert.equal(fake.outputs.cls, 'prod');
  assert.equal(fake.outputs.id, 'pj-paco-xxxx-joint-1');
  assert.equal(fake.outputs.version, '0.1.0');
  assert.equal(fake.failures.length, 0);
  assertNoGithubCalls(fake);
});

test('PO2: parse mode outputs cls and version and an empty id for a plain v tag', async () => {
  const fake = makeFake([]);
  await invoke(fake, { mode: 'parse', tag: 'v3.8.0' });
  assert.equal(fake.outputs.cls, 'v');
  assert.equal(fake.outputs.id, '');
  assert.equal(fake.outputs.version, '3.8.0');
  assert.equal(fake.failures.length, 0);
});

test('PO3: parse mode outputs the version without the suffix for a suffix tag', async () => {
  const fake = makeFake([]);
  await invoke(fake, { mode: 'parse', tag: 'v3.4.0-rc1-fat' });
  assert.equal(fake.outputs.cls, 'v-suffix');
  assert.equal(fake.outputs.id, '');
  assert.equal(fake.outputs.version, '3.4.0');
  assert.equal(fake.failures.length, 0);
});

test('PO4: parse mode outputs empty id and version and fails for an invalid tag', async () => {
  const fake = makeFake([]);
  await invoke(fake, { mode: 'parse', tag: 'prod/acme/v0.1.0-rc1' });
  assert.equal(fake.outputs.cls, 'invalid');
  assert.equal(fake.outputs.id, '');
  assert.equal(fake.outputs.version, '');
  assert.equal(fake.failures.length, 1);
  assert.notEqual(fake.failures[0], '');
});
