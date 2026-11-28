import { dashboardFetch } from './observationMode.ts'

export interface CodexConnection { provider: 'codex'; connected: boolean; expires_at?: number; inference_verified: boolean; auth_mode?: 'app_server' }
export interface CodexLogin {
  id: string; state: 'pending' | 'approved' | 'cancelled' | 'expired' | 'failed'
  user_code?: string; verification_url: string; auth_url?: string; expires_at: number; interval: number
  error?: string
}
export interface AcpProviderStatus {
  id: string
  label: string
  kind: 'acp'
  command: string | null
  args: string[]
  available: boolean
  version: string | null
  authenticated: boolean | null
  auth_owner: 'provider'
  command_env: string
  args_env: string
  install_url?: string
  install_command?: string
  login_command?: string
}

export interface ModelConnectionTestResult {
  ok: boolean
  provider: string
  model?: string | null
  latency_ms?: number
  inference_verified: boolean
  endpoint_verified?: boolean
  error?: string | null
}

export interface ProviderCredentialsState {
  providers: Record<string, { configured: boolean; saved: boolean }>
  default_model: string | null
}

const path = '/api/v1/agent/connections/codex'
async function request(url: string, method = 'GET', body?: object) {
  const response = await dashboardFetch(url, {
    method,
    headers: body ? { 'Content-Type': 'application/json' } : undefined,
    body: body ? JSON.stringify(body) : undefined,
    signal: AbortSignal.timeout(20_000),
  })
  const data = await response.json().catch(() => null)
  if (!response.ok) {
    const reason = data?.detail?.reason ?? data?.error ?? data?.message
    throw new Error(reason === 'agent_unavailable' ? '当前运行服务未启用对话功能，请先启动支持对话的运行模式。'
      : typeof reason === 'string' ? reason : `连接服务暂不可用（HTTP ${response.status}）`)
  }
  return data
}
function connection(value: CodexConnection): CodexConnection {
  if (value?.provider !== 'codex' || typeof value.connected !== 'boolean' || typeof value.inference_verified !== 'boolean') throw new Error('模型连接状态无效')
  return value
}
function login(value: CodexLogin): CodexLogin {
  if (!value || typeof value.id !== 'string'
    || typeof value.verification_url !== 'string' || !value.verification_url.startsWith('https://auth.openai.com/')
    || (value.user_code != null && typeof value.user_code !== 'string')
    || (value.auth_url != null && typeof value.auth_url !== 'string')
    || (value.error != null && typeof value.error !== 'string')
    || !['pending', 'approved', 'cancelled', 'expired', 'failed'].includes(value.state)
    || !Number.isFinite(value.expires_at) || !Number.isFinite(value.interval) || value.interval < 3) throw new Error('登录状态无效')
  return value
}
export async function getCodexConnection() { return connection(await request(path)) }
export async function startCodexLogin() { return login(await request(`${path}/login`, 'POST')) }
export async function pollCodexLogin(id: string) { return login(await request(`${path}/login/${encodeURIComponent(id)}/poll`, 'POST')) }
export async function cancelCodexLogin(id: string) { return login(await request(`${path}/login/${encodeURIComponent(id)}`, 'DELETE')) }
export async function disconnectCodex() { return connection(await request(path, 'DELETE')) }
export async function getAcpProviders(): Promise<AcpProviderStatus[]> {
  const value = await request('/api/v1/agent/providers')
  if (!value || !Array.isArray(value.providers)) throw new Error('Agent 提供商状态无效')
  return value.providers.map((item: AcpProviderStatus) => {
    if (typeof item?.id !== 'string' || item.kind !== 'acp' || typeof item.available !== 'boolean'
      || typeof item.command_env !== 'string' || !Array.isArray(item.args)) throw new Error('Agent 提供商状态无效')
    return item
  })
}

export async function testModelConnection(provider: string, model?: string): Promise<ModelConnectionTestResult> {
  const trimmedProvider = provider.trim()
  if (!trimmedProvider) throw new Error('请选择需要测试的模型提供商')
  const payload: { provider: string; model?: string } = { provider: trimmedProvider }
  const trimmedModel = model?.trim()
  if (trimmedModel) payload.model = trimmedModel
  const data = await request('/api/v1/agent/connections/test', 'POST', payload)
  if (!data || typeof data !== 'object'
    || typeof data.ok !== 'boolean'
    || typeof data.provider !== 'string'
    || typeof data.inference_verified !== 'boolean'
    || (data.model != null && typeof data.model !== 'string')
    || (data.latency_ms != null && !Number.isFinite(data.latency_ms))
    || (data.endpoint_verified != null && typeof data.endpoint_verified !== 'boolean')
    || (data.error != null && typeof data.error !== 'string')) {
    throw new Error('模型连接测试结果无效')
  }
  return data as ModelConnectionTestResult
}

export async function getProviderCredentials(): Promise<ProviderCredentialsState> {
  const data = await request('/api/v1/agent/connections/keys')
  if (!data || typeof data !== 'object' || !data.providers || typeof data.providers !== 'object') {
    throw new Error('密钥配置状态无效')
  }
  return data as ProviderCredentialsState
}

export async function saveProviderKey(provider: string, apiKey: string): Promise<{ provider: string; configured: boolean; saved: boolean }> {
  const trimmedProvider = provider.trim()
  const trimmedKey = apiKey.trim()
  if (!trimmedProvider || !trimmedKey) throw new Error('请输入有效的 API Key')
  return await request('/api/v1/agent/connections/provider', 'PUT', { provider: trimmedProvider, api_key: trimmedKey })
}

export async function deleteProviderKey(provider: string): Promise<{ provider: string; configured: boolean; saved: boolean }> {
  const trimmedProvider = provider.trim()
  if (!trimmedProvider) throw new Error('提供商无效')
  return await request(`/api/v1/agent/connections/provider/${encodeURIComponent(trimmedProvider)}`, 'DELETE')
}

export async function setDefaultModel(model: string): Promise<{ default_model: string | null }> {
  return await request('/api/v1/agent/connections/default-model', 'PUT', { model: model.trim() })
}
