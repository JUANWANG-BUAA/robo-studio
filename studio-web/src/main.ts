import { createApp } from 'vue'
import './styles/studio-tokens.scss'
import { registerBuiltinPlugins } from './sdk/registry'
import App from './App.vue'

registerBuiltinPlugins()

createApp(App).mount('#app')
