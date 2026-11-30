import { useEffect, useRef, useState } from 'react'
import { Check, ChevronDown, Copy, ExternalLink, KeyRound, Link, LoaderCircle, RotateCw, Star, Terminal, Trash2, X } from 'lucide-react'
import { ModalShell } from '../Modal'
import { cancelCodexLogin, deleteProviderKey, disconnectCodex, getAcpProviders, getCodexConnection,
  getProviderCredentials, pollCodexLogin, saveProviderKey, setDefaultModel, startCodexLogin,
  testModelConnection, type AcpProviderStatus, type CodexConnection, type CodexLogin, type ProviderCredentialsState } from '../../services/modelConnections.ts'
import { knownConversationModels, type ConversationOptions } from '../../services/agentConversation.ts'
import styles from './ModelConnections.module.css'

function isDebugMode(): boolean {
  return typeof window !== 'undefined' && new URLSearchParams(window.location.search).get('debug') === '1'
}

function formatDefaultModelError(reason: unknown, debug: boolean): string {
  const message = reason instanceof Error ? reason.message : String(reason)
  if (debug) return message
  if (/agent_unavailable|HTTP 503/i.test(message)) return '服务未连接'
  if (/unknown_model/i.test(message)) return '模型无效'
  if (/read.?only|observation|403/i.test(message)) return '只读模式不可修改'
  if (/^[a-z0-9_.:-]+$|^HTTP \d+/i.test(message.trim())) return '设置失败'
  return message || '设置失败'
}

function ProviderKeyForm({ provider, ready, onSaved }: {
  provider: string
  ready: boolean
  onSaved: () => void
}) {
  const [draft, setDraft] = useState('')
  const [saving, setSaving] = useState(false)
  const [status, setStatus] = useState('')
  const [err, setErr] = useState('')
  const [creds, setCreds] = useState<ProviderCredentialsState | null>(null)

  useEffect(() => {
    setDraft(''); setStatus(''); setErr('')
    if (typeof getProviderCredentials !== 'function') return
    let active = true
    getProviderCredentials().then(value => { if (active) setCreds(value) }).catch(() => undefined)
    return () => { active = false }
  }, [provider])

  const hasSavedKey = Boolean(creds?.providers?.[provider]?.saved)

  async function handleSave() {
    if (saving || !draft.trim() || typeof saveProviderKey !== 'function') return
    setSaving(true); setErr(''); setStatus('')
    try {
      await saveProviderKey(provider, draft)
      setDraft('')
      setStatus('密钥已保存')
      if (typeof getProviderCredentials === 'function') {
        getProviderCredentials().then(setCreds).catch(() => undefined)
      }
      onSaved()
    } catch (reason) {
      setErr(reason instanceof Error ? reason.message : String(reason))
    } finally { setSaving(false) }
  }

  async function handleClear() {
    if (saving || typeof deleteProviderKey !== 'function') return
    setSaving(true); setErr(''); setStatus('')
    try {
      await deleteProviderKey(provider)
      setStatus('已清除密钥')
      if (typeof getProviderCredentials === 'function') {
        getProviderCredentials().then(setCreds).catch(() => undefined)
      }
      onSaved()
    } catch (reason) {
      setErr(reason instanceof Error ? reason.message : String(reason))
    } finally { setSaving(false) }
  }

  return (
    <div className={styles.keySection}>
      <div className={styles.keyRow}>
        <KeyRound size={14} className={styles.keyIcon} aria-hidden="true" />
        <input
          type="password"
          className={styles.keyInput}
          value={draft}
          autoComplete="off"
          spellCheck={false}
          maxLength={512}
          disabled={saving}
          aria-label="API 密钥"
          placeholder={ready ? '输入新密钥更新' : '输入 API 密钥'}
          onChange={event => setDraft(event.target.value)}
          onKeyDown={event => { if (event.key === 'Enter') { event.preventDefault(); void handleSave() } }}
        />
        <button type="button" className={styles.keySaveBtn} disabled={saving || !draft.trim()} onClick={() => void handleSave()}>
          {saving ? '保存中…' : '保存'}
        </button>
        {hasSavedKey && (
          <button type="button" className={styles.keyClearBtn} disabled={saving} aria-label="清除密钥" title="清除密钥"
            onClick={() => void handleClear()}>
            <Trash2 size={13} aria-hidden="true" />
          </button>
        )}
      </div>
      {status && <p className={styles.testOk} role="status">{status}</p>}
      {err && <p className={styles.testFail} role="alert">{err}</p>}
    </div>
  )
}

function DefaultModelControl({ modelId, isDefault, onSaved, debugMode = false }: {
  modelId: string
  isDefault: boolean
  onSaved: () => void
  debugMode?: boolean
}) {
  const [busy, setBusy] = useState(false)
  const [err, setErr] = useState('')
  if (isDefault) return <span className={styles.defaultBadge}><Star size={11} aria-hidden="true" />默认</span>
  return (
    <>
      <button type="button" className={styles.defaultBtn} disabled={busy || typeof setDefaultModel !== 'function'}
        onClick={async () => {
          if (busy || typeof setDefaultModel !== 'function') return
          setBusy(true); setErr('')
          try { await setDefaultModel(modelId); onSaved() }
          catch (reason) { setErr(formatDefaultModelError(reason, debugMode)) }
          finally { setBusy(false) }
        }}>
        {busy ? '设置中…' : '设为默认'}
      </button>
      {err && <small className={styles.testFail} role="alert">{err}</small>}
    </>
  )
}

export function ModelConnections({ options, initialProvider, onClose, onChanged, embedded = false }: {
  options?: ConversationOptions | null; initialProvider?: string; onClose(): void; onChanged(): void; embedded?: boolean
}) {
  const [account, setAccount] = useState<CodexConnection | null>(null)
  const [login, setLogin] = useState<CodexLogin | null>(null)
  const [busy, setBusy] = useState(false)
  const [error, setError] = useState('')
  const [copied, setCopied] = useState<'code' | 'link' | 'command' | ''>('')
  const [copyError, setCopyError] = useState('')
  const [provider, setProvider] = useState(initialProvider || 'codex')
  const [acpProviders, setAcpProviders] = useState<AcpProviderStatus[]>([])
  const [testing, setTesting] = useState(false)
  const [testResults, setTestResults] = useState<Record<string, { ok: boolean; latency_ms?: number; error?: string | null }>>({})
  const changed = useRef(onChanged)
  useEffect(() => { changed.current = onChanged }, [onChanged])
  useEffect(() => { if (initialProvider) setProvider(initialProvider) }, [initialProvider])
  useEffect(() => {
    if (!copied) return
    const timer = setTimeout(() => setCopied(''), 2200)
    return () => clearTimeout(timer)
  }, [copied])
  useEffect(() => {
    let active = true
    getCodexConnection().then(value => { if (active) setAccount(value) })
      .catch(reason => { if (active) setError(String(reason.message ?? reason)) })
    return () => { active = false }
  }, [])
  useEffect(() => {
    let active = true
    getAcpProviders().then(value => { if (active) setAcpProviders(value) }).catch(() => undefined)
    return () => { active = false }
  }, [])
  useEffect(() => {
    if (!login || login.state !== 'pending' || busy || error) return
    let active = true
    const timer = setTimeout(async () => {
      try {
        const next = await pollCodexLogin(login.id)
        if (!active) return
        setLogin(next)
        if (next.state === 'approved') {
          setAccount(await getCodexConnection())
          if (active) changed.current()
        }
      } catch (reason) { if (active) setError(reason instanceof Error ? reason.message : String(reason)) }
    }, login.interval * 1000)
    return () => { active = false; clearTimeout(timer) }
  }, [login, busy, error])

  async function action(operation: () => Promise<void>) {
    if (busy) return
    setBusy(true); setError('')
    try { await operation() }
    catch (reason) { setError(reason instanceof Error ? reason.message : String(reason)) }
    finally { setBusy(false) }
  }
  const pending = login?.state === 'pending'
  async function copy(value: string, kind: 'code' | 'link' | 'command') {
    setCopyError('')
    try { await navigator.clipboard.writeText(value); setCopied(kind) }
    catch { setCopyError('请手动复制下方内容') }
  }
  function close() {
    if (busy) return
    void (async () => {
      setBusy(true)
      try {
        if (pending) await cancelCodexLogin(login.id)
      } catch {
        // Best-effort cancel so modal dismissal is never trapped on network/404 errors.
      } finally {
        setBusy(false)
        onClose()
      }
    })()
  }
  const debugMode = isDebugMode()
  const providerOrder = embedded
    ? ['moonshot', 'claude', 'openai', 'qwen', 'grok']
    : ['moonshot', 'claude', 'openai', 'qwen', 'grok', 'acp']
  const rawProviders = [...new Set(['codex', ...(options?.models.map(model => model.provider).filter((id): id is string => Boolean(id)) ?? []), ...providerOrder])]
  const providers = embedded ? rawProviders.filter(id => id !== 'acp') : rawProviders
  const activeProvider = providers.includes(provider) ? provider : providers[0]
  const labels: Record<string, string> = { codex: 'Codex', openai: 'OpenAI', moonshot: 'Kimi', claude: 'Claude', qwen: 'Qwen', grok: 'Grok', acp: '外部代理' }
  const icons: Record<string, string> = { codex: 'openai.svg', openai: 'openai.svg', moonshot: 'moonshot.ico', claude: 'anthropic.png', qwen: 'qwen.png', grok: 'grok.ico' }
  const allModels = options?.models ?? knownConversationModels
  const models = allModels.filter(model => model.provider === activeProvider)
  const acpModels = allModels.filter(model => model.provider === 'acp')
  const acpReady = acpModels.some(model => model.configured === true)
  const ready = models.some(model => model.configured === true)
  const currentTest = testResults[activeProvider]

  async function runTestFor(targetProvider: string) {
    if (testing || busy || typeof testModelConnection !== 'function') return
    const list = allModels.filter(model => model.provider === targetProvider)
    const targetModel = list.find(model => model.configured)?.id ?? (targetProvider === 'acp' ? undefined : list[0]?.id)
    setTesting(true)
    try {
      const result = await testModelConnection(targetProvider, targetModel)
      setTestResults({
        ...testResults,
        [targetProvider]: { ok: result.ok, latency_ms: result.latency_ms, error: result.error },
      })
    } catch (reason) {
      setTestResults({
        ...testResults,
        [targetProvider]: { ok: false, error: reason instanceof Error ? reason.message : String(reason) },
      })
    } finally { setTesting(false) }
  }
  function refreshStatusFor(targetProvider: string) {
    changed.current()
    if (targetProvider === 'codex' && typeof getCodexConnection === 'function') {
      getCodexConnection().then(setAccount).catch(() => undefined)
    } else if (targetProvider === 'acp' && typeof getAcpProviders === 'function') {
      getAcpProviders().then(setAcpProviders).catch(() => undefined)
    }
  }
  const renderTestNotice = (result?: { ok: boolean; latency_ms?: number; error?: string | null }) => result ? (
    <p className={result.ok ? styles.testOk : styles.testFail} role="status">
      {result.ok
        ? `连接正常${typeof result.latency_ms === 'number' ? ` · ${Math.round(result.latency_ms)} ms` : ''}`
        : `测试失败：${result.error || '连接不可用'}`}
    </p>
  ) : null

  const externalAgentBlock = (
    <div className={styles.advancedBody}>
      <div className={styles.summary}>
        <strong>本地外部代理</strong>
        <span className={styles.status} data-ready={acpReady}>{acpReady ? '已就绪' : '未配置'}</span>
      </div>
      <div className={styles.actions}>
        <button type="button" disabled={busy || testing} onClick={() => refreshStatusFor('acp')}><RotateCw size={12} aria-hidden="true" />刷新状态</button>
        <button type="button" disabled={busy || testing} onClick={() => void runTestFor('acp')}>{testing ? '测试中…' : '测试连接'}</button>
      </div>
      {renderTestNotice(testResults.acp)}
      {acpProviders.length > 0 && (
        <div className={styles.providerSetup}>
          {acpProviders.map(status => (
            <div className={styles.providerRow} key={status.id}>
              <div className={styles.providerMeta}>
                <strong>{status.label}</strong>
                <span data-ready={status.available}>{status.available ? (status.version ? `已就绪 · ${status.version}` : '已就绪') : '未安装'}</span>
              </div>
              {status.install_url && !status.available && (
                <div className={styles.providerActions}>
                  <a href={status.install_url} target="_blank" rel="noreferrer">安装指南 <ExternalLink size={12} /></a>
                </div>
              )}
            </div>
          ))}
        </div>
      )}
    </div>
  )

  const body = <>
    <div className={styles.tabs} role="tablist" aria-label="模型账号" onKeyDown={event => {
      if (!['ArrowLeft', 'ArrowRight', 'Home', 'End'].includes(event.key)) return
      event.preventDefault()
      const index = providers.indexOf(activeProvider)
      const next = event.key === 'Home' ? 0 : event.key === 'End' ? providers.length - 1
        : (index + (event.key === 'ArrowRight' ? 1 : -1) + providers.length) % providers.length
      setProvider(providers[next])
      event.currentTarget.querySelectorAll<HTMLButtonElement>('[role="tab"]')[next]?.focus()
    }}>
      {providers.map(id => {
        const providerModels = allModels.filter(model => model.provider === id)
        const providerReady = id === 'codex'
          ? Boolean(account?.connected || providerModels.some(model => model.configured === true))
          : providerModels.some(model => model.configured === true)
        return <button key={id} id={`connection-tab-${id}`} role="tab" type="button"
          aria-selected={activeProvider === id} aria-controls="model-connection-panel" tabIndex={activeProvider === id ? 0 : -1}
          onClick={() => setProvider(id)}>
          {icons[id] ? <img src={`/assets/providers/${icons[id]}`} width={15} height={15} alt="" />
            : <Terminal size={14} className={styles.tabFallbackIcon} aria-hidden="true" />}
          <span>{labels[id] ?? id}<small data-ready={providerReady || undefined}>{providerReady ? '已连接' : '未连接'}</small></span>{id === 'codex' && pending && <i className={styles.tabPending} aria-label="等待授权" />}
        </button>
      })}
    </div>
    <section key={activeProvider} id="model-connection-panel" className={styles.panel} role="tabpanel" aria-labelledby={`connection-tab-${activeProvider}`}>
      {activeProvider === 'codex' ? <>
        <div className={styles.summary}>
          <strong>ChatGPT 账号</strong>
          <span className={styles.status} data-ready={account?.connected}>{account?.connected ? '已授权' : pending ? '等待授权' : account ? '未连接' : '读取中…'}</span>
        </div>
        {pending ? <>
          {login.user_code && <div className={styles.code}>
            <span>验证码</span><code>{login.user_code}</code>
            <button type="button" aria-label="复制验证码" title="复制验证码" onClick={() => void copy(login.user_code!, 'code')}>{copied === 'code' ? <Check size={15} /> : <Copy size={15} />}</button>
          </div>}
          {!login.user_code && <div className={styles.linkBox}>
            <span>登录链接</span>
            <code title={login.auth_url || login.verification_url}>{login.auth_url || login.verification_url}</code>
            <button type="button" aria-label="复制授权地址" title="复制授权地址" onClick={() => void copy(login.auth_url || login.verification_url, 'link')}>
              {copied === 'link' ? <Check size={15} /> : <Copy size={15} />}
            </button>
          </div>}
          <div className={styles.caption}><span><LoaderCircle size={11} />等待官方授权</span><span>{new Date(login.expires_at * 1000).toLocaleTimeString()} 前有效</span></div>
          <div className={styles.actions}>
            <button className={styles.cancel} disabled={busy} onClick={() => void action(async () => setLogin(await cancelCodexLogin(login.id)))}>取消</button>
            <button type="button" aria-label="复制登录链接" onClick={() => void copy(login.auth_url || login.verification_url, 'link')}>{copied === 'link' ? <Check size={13} /> : <Link size={13} />}{copied === 'link' ? '已复制' : '复制链接'}</button>
            <a className={styles.primary} href={login.auth_url || login.verification_url} target="_blank" rel="noreferrer">前往登录 <ExternalLink size={13} /></a>
          </div>
          <details className={styles.help}><summary>无法打开？</summary><p>复制链接并在常用浏览器中打开完成登录。</p><code>{login.auth_url || login.verification_url}</code></details>
          <span className={styles.srOnly} role="status">{copied === 'link' ? '登录链接已复制' : copied === 'code' ? '验证码已复制' : ''}</span>
          {copyError && <p className={styles.error} role="alert">{copyError}</p>}
        </> : <>
          {!embedded && !account?.connected && <p className={styles.description}>使用 ChatGPT 账号登录。</p>}
          <div className={styles.actions}>
            <button type="button" disabled={busy || testing} onClick={() => refreshStatusFor('codex')}><RotateCw size={12} aria-hidden="true" />刷新状态</button>
            <button type="button" disabled={busy || testing} onClick={() => void runTestFor('codex')}>{testing ? '测试中…' : '测试连接'}</button>
            {account?.connected ? <>
              <button type="button" disabled={busy} onClick={() => void action(async () => {
                setCopied(''); setCopyError(''); setLogin(await startCodexLogin())
              })}>重新登录</button>
              <button type="button" disabled={busy} onClick={() => void action(async () => {
                setAccount(await disconnectCodex()); setLogin(null); changed.current()
              })}>断开连接</button>
            </> : <button type="button" className={styles.primary} disabled={busy} onClick={() => void action(async () => {
              setCopied(''); setCopyError(''); setLogin(await startCodexLogin())
            })}>{busy ? '处理中…' : '登录'}</button>}
          </div>
          {renderTestNotice(currentTest)}
          {account?.connected && models.length > 0 && (
            <details className={styles.help}><summary>模型列表 · {models.length}</summary><ul>{models.map(model => <li key={model.id}>
              <span>{model.label}</span>
              <span className={styles.modelRowMeta}>
                <DefaultModelControl modelId={model.id} isDefault={options?.default_model === model.id} onSaved={() => refreshStatusFor('codex')} debugMode={debugMode} />
              </span>
            </li>)}</ul></details>
          )}
        </>}
        {login && !pending && (login.state === 'failed' || login.state === 'expired'
          ? <p className={styles.error} role="alert">{login.error || (login.state === 'expired' ? '链接已过期，请重试' : '授权未完成，请重试')}</p>
          : <p className={styles.notice} role="status">{{ approved: '授权已保存', cancelled: '已取消登录' }[login.state as 'approved' | 'cancelled']}</p>)}
        {error && <div className={styles.error} role="alert">{error}<button onClick={() => void action(async () => { setAccount(await getCodexConnection()) })}>重试</button></div>}
      </> : activeProvider === 'acp' ? externalAgentBlock : <>
        <div className={styles.summary}>
          <strong>{`${labels[activeProvider] ?? activeProvider} API`}</strong>
          <span className={styles.status} data-ready={ready}>{ready ? '已配置' : '未配置'}</span>
        </div>
        <ProviderKeyForm provider={activeProvider} ready={ready} onSaved={() => refreshStatusFor(activeProvider)} />
        {debugMode && !ready && !embedded && models[0]?.key_env && <code className={styles.envKey}>{models[0].key_env}</code>}
        <div className={styles.actions}>
          <button type="button" disabled={busy || testing} onClick={() => refreshStatusFor(activeProvider)}><RotateCw size={12} aria-hidden="true" />刷新状态</button>
          <button type="button" disabled={busy || testing} onClick={() => void runTestFor(activeProvider)}>{testing ? '测试中…' : '测试连接'}</button>
        </div>
        {renderTestNotice(currentTest)}
        <details className={styles.help}><summary>模型列表 · {models.length}</summary><ul>{models.map(model => <li key={model.id}>
          <span>{model.label}</span>
          <span className={styles.modelRowMeta}>
            {model.configured && <DefaultModelControl modelId={model.id} isDefault={options?.default_model === model.id} onSaved={() => refreshStatusFor(activeProvider)} debugMode={debugMode} />}
            <small>{model.configured ? '已配置' : '未配置'}</small>
          </span>
        </li>)}</ul></details>
      </>}
    </section>
    {embedded && (
      <details className={styles.advanced}>
        <summary><span>高级连接</span><ChevronDown size={14} /></summary>
        {externalAgentBlock}
      </details>
    )}
  </>
  if (embedded) {
    return <div className={styles.embedded}>{body}</div>
  }
  return <ModalShell open title="模型账号" onClose={close} className={styles.dialog}
    headerAction={<button type="button" data-modal-cancel disabled={busy} className={styles.close} aria-label="关闭模型连接" onClick={close}><X size={17} /></button>}>
    {body}
  </ModalShell>
}
