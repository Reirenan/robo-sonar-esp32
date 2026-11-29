import streamlit as st

st.set_page_config(page_title="Teste")

st.title("TESTE DO STREAMLIT 🤖")

st.success("Se você está vendo esta mensagem, o Streamlit está funcionando.")

st.write("Depois vamos carregar a IHM completa do carrinho.")

if st.button("Testar botão"):
    st.write("Botão funcionando!")