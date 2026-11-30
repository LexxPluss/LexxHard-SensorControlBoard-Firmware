'use strict';

const { test } = require('node:test');
const assert = require('node:assert/strict');
const { spawnSync, execFileSync } = require('node:child_process');
const fs = require('node:fs');
const os = require('node:os');
const path = require('node:path');

const SCRIPT = path.join(__dirname, 'check-tag-branch.sh');

const env = {
  ...process.env,
  GIT_AUTHOR_NAME: 't',
  GIT_AUTHOR_EMAIL: 't@example.com',
  GIT_COMMITTER_NAME: 't',
  GIT_COMMITTER_EMAIL: 't@example.com',
};

function git(cwd, ...args) {
  return execFileSync('git', args, { cwd, encoding: 'utf8', env });
}

function commit(work, file, text) {
  fs.writeFileSync(path.join(work, file), text);
  git(work, 'add', file);
  git(work, 'commit', '-m', `add ${file}`);
  return git(work, 'rev-parse', 'HEAD').trim();
}

function makeRepos() {
  const dir = fs.mkdtempSync(path.join(os.tmpdir(), 'ctb-'));
  const origin = path.join(dir, 'origin.git');
  const work = path.join(dir, 'work');
  git(dir, 'init', '--bare', '-b', 'main', origin);
  git(dir, 'clone', origin, work);
  git(work, 'checkout', '-b', 'main');
  const c1 = commit(work, 'a.txt', 'a');
  git(work, 'push', 'origin', 'main');
  return { dir, work, c1, git };
}

function runScript(work, args) {
  const result = spawnSync('bash', [SCRIPT, ...args], { cwd: work, encoding: 'utf8' });
  return { status: result.status, output: result.stdout + result.stderr };
}

test('B1: the commit is the tip of prod/acme', () => {
  const { dir, work } = makeRepos();
  try {
    const c2 = commit(work, 'b.txt', 'b');
    git(work, 'push', 'origin', 'HEAD:refs/heads/prod/acme');
    git(work, 'fetch', 'origin');
    const result = runScript(work, [c2, 'acme']);
    assert.equal(result.status, 0);
  } finally {
    fs.rmSync(dir, { recursive: true, force: true });
  }
});

test('B2: the commit is an older commit contained in prod/acme', () => {
  const { dir, work, c1 } = makeRepos();
  try {
    commit(work, 'b.txt', 'b');
    git(work, 'push', 'origin', 'HEAD:refs/heads/prod/acme');
    git(work, 'fetch', 'origin');
    const result = runScript(work, [c1, 'acme']);
    assert.equal(result.status, 0);
  } finally {
    fs.rmSync(dir, { recursive: true, force: true });
  }
});

test('B3: no branch prod/acme exists', () => {
  const { dir, work, c1 } = makeRepos();
  try {
    git(work, 'fetch', 'origin');
    const result = runScript(work, [c1, 'acme']);
    assert.equal(result.status, 1);
    assert.match(result.output, /does not exist/);
  } finally {
    fs.rmSync(dir, { recursive: true, force: true });
  }
});

test('B4: the commit is only on another branch', () => {
  const { dir, work } = makeRepos();
  try {
    commit(work, 'b.txt', 'b');
    git(work, 'push', 'origin', 'HEAD:refs/heads/prod/acme');
    git(work, 'checkout', '-b', 'feature');
    const c3 = commit(work, 'c.txt', 'c');
    git(work, 'push', 'origin', 'feature');
    git(work, 'fetch', 'origin');
    const result = runScript(work, [c3, 'acme']);
    assert.equal(result.status, 1);
    assert.match(result.output, /is not on/);
  } finally {
    fs.rmSync(dir, { recursive: true, force: true });
  }
});

test('B5: a prefix of the branch name does not match', () => {
  const { dir, work } = makeRepos();
  try {
    const tip = commit(work, 'b.txt', 'b');
    git(work, 'push', 'origin', 'HEAD:refs/heads/prod/acme');
    git(work, 'fetch', 'origin');
    const result = runScript(work, [tip, 'ac']);
    assert.equal(result.status, 1);
    assert.match(result.output, /does not exist/);
  } finally {
    fs.rmSync(dir, { recursive: true, force: true });
  }
});

test('B6: wrong number of arguments', () => {
  const { dir, work } = makeRepos();
  try {
    const result = runScript(work, []);
    assert.equal(result.status, 2);
    assert.match(result.output, /usage/i);
  } finally {
    fs.rmSync(dir, { recursive: true, force: true });
  }
});
